#include "ESEKF_Attitude.h"

namespace {

constexpr float varianceFromSigma(float sigma) {
    return sigma * sigma;
}

inline float atLeast(float value, float lowerBound) {
    return (value < lowerBound) ? lowerBound : value;
}

// Chỉ số các nhóm trong vector sai số 6 chiều errorState[6]
constexpr int IDX_ATTITUDE_ERR = 0;   // 0..2 : dθ  (sai số góc Roll, Pitch, Yaw)
constexpr int IDX_GYRO_BIAS    = 3;   // 3..5 : dbg (sai số trôi Gyro X, Y, Z)

// Hằng số an toàn số học
constexpr float MAX_VALID_DT_S            = 0.1f;
constexpr float MIN_DIAG_VARIANCE         = 1e-7f;
constexpr float MIN_INNOVATION_VARIANCE   = 1e-9f;
constexpr float MIN_SIGMA                 = 1e-6f;
constexpr float NIS_EMA_ALPHA             = 0.01f;

// Ngưỡng |accel| dùng cho căn chỉnh ban đầu
constexpr float INIT_ACCEL_GATE_LOW_G     = 0.6f;
constexpr float INIT_ACCEL_GATE_HIGH_G    = 1.4f;

// m_ref mặc định trước khi học được
constexpr float DEFAULT_MAG_REF_NORTH = 0.866f;
constexpr float DEFAULT_MAG_REF_EAST  = 0.0f;
constexpr float DEFAULT_MAG_REF_DOWN  = 0.500f;

ESEKF_Params makeParamsFromNoise(float gyroArw, float accel, float biasGyro,
                                 float biasMag, float mag) {
    ESEKF_Params p;
    p.gyroNoiseArw_degPerSqrtS = gyroArw;
    p.accelNoise_g             = accel;
    p.gyroBiasWalk_dpsPerSqrtS = biasGyro;
    p.magBiasWalk_normPerSqrtS = biasMag;
    p.magNoise_norm            = mag;
    return p;
}

} // namespace

// =============================================================================
// CONSTRUCTOR
// =============================================================================
ESEKF_Attitude::ESEKF_Attitude(const ESEKF_Params& params) {
    _invertAccelZ        = false;
    _magRefValid         = false;
    _magExpectedNorm     = 0.0f;
    _magRejectCount      = 0;
    _magRefNED[0]        = DEFAULT_MAG_REF_NORTH;
    _magRefNED[1]        = DEFAULT_MAG_REF_EAST;
    _magRefNED[2]        = DEFAULT_MAG_REF_DOWN;
    _isCompassActive     = false;
    _spinLastDetectMs    = 0;
    _compassLastUpdateMs = 0;
    _lastMagFuseMs       = 0;

    setParams(params);
    reset();
}

ESEKF_Attitude::ESEKF_Attitude(float sigmaGyroArw_degPerSqrtS,
                               float sigmaAccel_g,
                               float sigmaBiasGyro_dpsPerSqrtS,
                               float sigmaBiasMag_normPerSqrtS,
                               float sigmaMag_norm)
    : ESEKF_Attitude(makeParamsFromNoise(sigmaGyroArw_degPerSqrtS, sigmaAccel_g,
                                         sigmaBiasGyro_dpsPerSqrtS,
                                         sigmaBiasMag_normPerSqrtS, sigmaMag_norm)) {
}

// =============================================================================
// setParams — Áp dụng tham số mới (kẹp an toàn), không reset trạng thái
// =============================================================================
void ESEKF_Attitude::setParams(const ESEKF_Params& params) {
    _params = params;

    _params.gyroNoiseArw_degPerSqrtS = atLeast(_params.gyroNoiseArw_degPerSqrtS, MIN_SIGMA);
    _params.accelNoise_g             = atLeast(_params.accelNoise_g,             MIN_SIGMA);
    _params.magNoise_norm            = atLeast(_params.magNoise_norm,            MIN_SIGMA);
    _params.gyroBiasWalk_dpsPerSqrtS = atLeast(_params.gyroBiasWalk_dpsPerSqrtS, MIN_SIGMA);
    _params.magBiasWalk_normPerSqrtS = atLeast(_params.magBiasWalk_normPerSqrtS, MIN_SIGMA);

    _params.initAttitudeSigma_deg = atLeast(_params.initAttitudeSigma_deg, MIN_SIGMA);
    _params.initGyroBiasSigma_dps = atLeast(_params.initGyroBiasSigma_dps, MIN_SIGMA);
    _params.initMagBiasSigma_norm = atLeast(_params.initMagBiasSigma_norm, MIN_SIGMA);

    if (!(_params.accelGateLow_g < _params.accelGateHigh_g)) {
        const ESEKF_Params defaults = ESEKF_Params();
        _params.accelGateLow_g  = defaults.accelGateLow_g;
        _params.accelGateHigh_g = defaults.accelGateHigh_g;
    }
    _params.accelAdaptGain    = atLeast(_params.accelAdaptGain,    0.0f);
    _params.innovationGate    = atLeast(_params.innovationGate,    1.0f);
    _params.spinThreshold_dps = atLeast(_params.spinThreshold_dps, 0.0f);
    _params.magBiasLimit_norm = atLeast(_params.magBiasLimit_norm, 0.0f);

    _recomputeNoiseVariances();
}

void ESEKF_Attitude::setNoiseParams(float sigmaGyroArw_degPerSqrtS,
                                    float sigmaAccel_g,
                                    float sigmaBiasGyro_dpsPerSqrtS,
                                    float sigmaBiasMag_normPerSqrtS,
                                    float sigmaMag_norm) {
    ESEKF_Params p = _params;
    p.gyroNoiseArw_degPerSqrtS = sigmaGyroArw_degPerSqrtS;
    p.accelNoise_g             = sigmaAccel_g;
    p.gyroBiasWalk_dpsPerSqrtS = sigmaBiasGyro_dpsPerSqrtS;
    p.magBiasWalk_normPerSqrtS = sigmaBiasMag_normPerSqrtS;
    p.magNoise_norm            = sigmaMag_norm;
    setParams(p);
}

void ESEKF_Attitude::_recomputeNoiseVariances() {
    Q_gyro   = varianceFromSigma(_params.gyroNoiseArw_degPerSqrtS * QM_DEG2RAD);
    Q_bias_g = varianceFromSigma(_params.gyroBiasWalk_dpsPerSqrtS * QM_DEG2RAD);
    R_accel  = varianceFromSigma(_params.accelNoise_g);
    Q_bias_m = varianceFromSigma(_params.magBiasWalk_normPerSqrtS);
    R_mag    = varianceFromSigma(_params.magNoise_norm);
}

// =============================================================================
// reset — Đặt lại trạng thái phẳng và ma trận P đường chéo 6x6
// =============================================================================
void ESEKF_Attitude::reset() {
    q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
    for (int i = 0; i < 3; i++) {
        gyroBias[i]        = 0.0f;
        magHardIronBias[i] = 0.0f;
        _gyroUnbiased[i]   = 0.0f;
    }

    for (int i = 0; i < 6; i++) {
        errorState[i] = 0.0f;
        for (int j = 0; j < 6; j++) P[i][j] = 0.0f;
    }

    const float initAttitudeVariance_rad2 =
        varianceFromSigma(_params.initAttitudeSigma_deg * QM_DEG2RAD);
    const float initGyroBiasVariance =
        varianceFromSigma(_params.initGyroBiasSigma_dps * QM_DEG2RAD);

    for (int i = 0; i < 3; i++) {
        P[IDX_ATTITUDE_ERR + i][IDX_ATTITUDE_ERR + i] = initAttitudeVariance_rad2;
        P[IDX_GYRO_BIAS    + i][IDX_GYRO_BIAS    + i] = initGyroBiasVariance;
    }

    _magRefValid     = false;
    _magExpectedNorm = 0.0f;
    _magRejectCount  = 0;
    resetDiagnostics();
}

// =============================================================================
// BƯỚC 0: initAttitude — Căn chỉnh góc ban đầu có bù nghiêng la bàn (Cold-start)
// =============================================================================
void ESEKF_Attitude::initAttitude(float ax_g, float ay_g, float az_g,
                                  float mx_raw, float my_raw, float mz_raw,
                                  float declination_deg) {
    reset();

    const float azCorrected_g = _invertAccelZ ? -az_g : az_g;

    const float accelNorm_g = sqrtf(ax_g*ax_g + ay_g*ay_g + azCorrected_g*azCorrected_g);
    if (accelNorm_g < INIT_ACCEL_GATE_LOW_G || accelNorm_g > INIT_ACCEL_GATE_HIGH_G) {
        return;
    }

    const float invAccelNorm = 1.0f / accelNorm_g;
    const float axUnit = ax_g          * invAccelNorm;
    const float ayUnit = ay_g          * invAccelNorm;
    const float azUnit = azCorrected_g * invAccelNorm;

    // 1. Roll và Pitch ban đầu từ trọng lực (Chuẩn Euler ZYX)
    const float roll0_rad  = atan2f(ayUnit, azUnit);
    const float pitch0_rad = atan2f(-axUnit, sqrtf(ayUnit*ayUnit + azUnit*azUnit));
    float yaw0_rad = 0.0f;

    // 2. Yaw ban đầu có bù nghiêng từ la bàn
    const float magNorm = sqrtf(mx_raw*mx_raw + my_raw*my_raw + mz_raw*mz_raw);
    if (magNorm > QM_NORM_EPS) {
        const float cosR = cosf(roll0_rad),  sinR = sinf(roll0_rad);
        const float cosP = cosf(pitch0_rad), sinP = sinf(pitch0_rad);

        const float xHoriz = mx_raw * cosP + my_raw * sinP * sinR + mz_raw * sinP * cosR;
        const float yHoriz = my_raw * cosR - mz_raw * sinR;

        float heading_cw_deg = atan2f(-yHoriz, xHoriz) * QM_RAD2DEG + declination_deg;
        if (heading_cw_deg >  180.0f) heading_cw_deg -= 360.0f;
        if (heading_cw_deg < -180.0f) heading_cw_deg += 360.0f;
        // Nội bộ ESEKF dùng hệ FLU tay phải (+Yaw = CCW = -heading_cw)
        yaw0_rad = -heading_cw_deg * QM_DEG2RAD;
    }

    // 3. Quaternion ban đầu
    eulerToQuat(roll0_rad, pitch0_rad, yaw0_rad, q);
    quatNormalize(q);

    // 4. Vector từ trường tham chiếu NED (m_ref) & Biên độ chuẩn (_magExpectedNorm)
    if (magNorm > QM_NORM_EPS) {
        const float invMagNorm = 1.0f / magNorm;
        rotateBodyVectorToNED(q, mx_raw*invMagNorm, my_raw*invMagNorm, mz_raw*invMagNorm,
                              _magRefNED[0], _magRefNED[1], _magRefNED[2]);
        const float refNorm = sqrtf(_magRefNED[0]*_magRefNED[0]
                                  + _magRefNED[1]*_magRefNED[1]
                                  + _magRefNED[2]*_magRefNED[2]);
        if (refNorm > QM_NORM_EPS) {
            const float invRefNorm = 1.0f / refNorm;
            _magRefNED[0] *= invRefNorm;
            _magRefNED[1] *= invRefNorm;
            _magRefNED[2] *= invRefNorm;
            _magExpectedNorm = magNorm;
            _magRefValid = true;
        }
    }
}

void ESEKF_Attitude::setMagReference(float mx_ned, float my_ned, float mz_ned) {
    const float norm = sqrtf(mx_ned*mx_ned + my_ned*my_ned + mz_ned*mz_ned);
    if (norm < QM_NORM_EPS) return;
    const float invNorm = 1.0f / norm;
    _magRefNED[0] = mx_ned * invNorm;
    _magRefNED[1] = my_ned * invNorm;
    _magRefNED[2] = mz_ned * invNorm;
    _magRefValid = true;
}

// =============================================================================
// BƯỚC 1: DỰ ĐOÁN (Predict 500Hz)
// =============================================================================
void ESEKF_Attitude::predict(float gx_radps, float gy_radps, float gz_radps, float dt_s) {
    if (dt_s <= 0.0f || dt_s > MAX_VALID_DT_S) return;

    _gyroUnbiased[0] = gx_radps - gyroBias[0];
    _gyroUnbiased[1] = gy_radps - gyroBias[1];
    _gyroUnbiased[2] = gz_radps - gyroBias[2];

    _propagateNominal(_gyroUnbiased[0], _gyroUnbiased[1], _gyroUnbiased[2], dt_s);
    _propagateCovariance(dt_s);
}

void ESEKF_Attitude::_propagateNominal(float wx_radps, float wy_radps, float wz_radps, float dt_s) {
    const float rotVec_rad[3] = { wx_radps * dt_s, wy_radps * dt_s, wz_radps * dt_s };
    float dq[4];
    quatExpMap(rotVec_rad, dq);

    float q_new[4];
    quatMultiply(q, dq, q_new);
    quatNormalize(q_new);

    q[0] = q_new[0]; q[1] = q_new[1]; q[2] = q_new[2]; q[3] = q_new[3];
}

// =============================================================================
// LAN TRUYỀN MA TRẬN HIỆP PHƯƠNG SAI P (6x6)
// =============================================================================
void ESEKF_Attitude::_propagateCovariance(float dt_s) {
    _applyStateTransition(dt_s);
    _addProcessNoise(dt_s);
    _enforceSymmetryAndPositivity();
}

void ESEKF_Attitude::_applyStateTransition(float dt_s) {
    const float wx = _gyroUnbiased[0] * dt_s;
    const float wy = _gyroUnbiased[1] * dt_s;
    const float wz = _gyroUnbiased[2] * dt_s;

    // Pass 1: P = Φ * P (chỉ 3 hàng đầu 0, 1, 2 thay đổi trên 6 cột)
    float r0[6], r1[6], r2[6];
    for (int j = 0; j < 6; j++) {
        r0[j] = P[0][j]; r1[j] = P[1][j]; r2[j] = P[2][j];
    }

    for (int j = 0; j < 6; j++) {
        P[0][j] =  r0[j]    + wz*r1[j] - wy*r2[j] - dt_s*P[3][j];
        P[1][j] = -wz*r0[j] + r1[j]    + wx*r2[j] - dt_s*P[4][j];
        P[2][j] =  wy*r0[j] - wx*r1[j] + r2[j]    - dt_s*P[5][j];
    }

    // Pass 2: P = P * Φ^T (chỉ 3 cột đầu 0, 1, 2 thay đổi trên 6 hàng)
    for (int i = 0; i < 6; i++) {
        const float c0 = P[i][0], c1 = P[i][1], c2 = P[i][2];
        const float c3 = P[i][3], c4 = P[i][4], c5 = P[i][5];

        P[i][0] =  c0    + wz*c1 - wy*c2 - dt_s*c3;
        P[i][1] = -wz*c0 + c1    + wx*c2 - dt_s*c4;
        P[i][2] =  wy*c0 - wx*c1 + c2    - dt_s*c5;
    }
}

void ESEKF_Attitude::_addProcessNoise(float dt_s) {
    for (int i = 0; i < 3; i++) {
        P[IDX_ATTITUDE_ERR + i][IDX_ATTITUDE_ERR + i] += Q_gyro   * dt_s;
        P[IDX_GYRO_BIAS    + i][IDX_GYRO_BIAS    + i] += Q_bias_g * dt_s;
    }
}

void ESEKF_Attitude::_enforceSymmetryAndPositivity() {
    for (int i = 0; i < 6; i++) {
        for (int j = i + 1; j < 6; j++) {
            const float sym = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = P[j][i] = sym;
        }
        if (P[i][i] < MIN_DIAG_VARIANCE) P[i][i] = MIN_DIAG_VARIANCE;
    }
}

// =============================================================================
// _sequentialScalarUpdate — Cập nhật vô hướng tối ưu 6x6
// Do H chỉ khác 0 ở 3 cột góc (0, 1, 2), chỉ truyền Hrow[3] để giảm phép nhân!
// =============================================================================
bool ESEKF_Attitude::_sequentialScalarUpdate(const float Hrow[3], float innovation,
                                             float R_noise, ESEKF_MeasurementStats& stats,
                                             bool applyGate) {
    // 1. PHt = P * Hrow^T (vector 6x1, chỉ nhân 3 cột đầu vì Hrow[3..5] = 0)
    float PHt[6];
    for (int i = 0; i < 6; i++) {
        PHt[i] = P[i][0] * Hrow[0] + P[i][1] * Hrow[1] + P[i][2] * Hrow[2];
    }

    // 2. Phương sai innovation: S = Hrow * PHt + R
    const float innovationVar = R_noise + Hrow[0]*PHt[0] + Hrow[1]*PHt[1] + Hrow[2]*PHt[2];
    if (innovationVar < MIN_INNOVATION_VARIANCE) return false;

    // Trừ phần H * δx đã tích lũy từ các trục trước trong Sequential Update
    const float residual = innovation - (Hrow[0] * errorState[0] +
                                         Hrow[1] * errorState[1] +
                                         Hrow[2] * errorState[2]);

    const float invInnovationVar = 1.0f / innovationVar;
    const float nis = residual * residual * invInnovationVar;
    stats.lastInnovation    = residual;
    stats.lastInnovationVar = innovationVar;
    stats.lastNis           = nis;

    // 3. Chi-squared Innovation Gate
    if (applyGate && (nis > _params.innovationGate)) {
        stats.rejected++;
        return false;
    }

    stats.meanNis = (stats.accepted == 0)
                  ? nis
                  : stats.meanNis + NIS_EMA_ALPHA * (nis - stats.meanNis);
    stats.accepted++;

    // 4. Cập nhật P (6x6) theo Rank-1 downdate
    for (int i = 0; i < 6; i++) {
        const float phtScaled_i = PHt[i] * invInnovationVar;
        for (int j = i; j < 6; j++) {
            P[i][j] -= phtScaled_i * PHt[j];
            P[j][i] = P[i][j];
        }
        if (P[i][i] < MIN_DIAG_VARIANCE) P[i][i] = MIN_DIAG_VARIANCE;
    }

    // 5. Tích lũy sai số trạng thái 6 chiều
    const float gainTimesInnovation = residual * invInnovationVar;
    for (int i = 0; i < 6; i++) {
        errorState[i] += PHt[i] * gainTimesInnovation;
    }

    return true;
}

int ESEKF_Attitude::_fuseVectorMeasurement(const float measured[3],
                                           const float predicted[3],
                                           float R_noise,
                                           ESEKF_MeasurementStats& stats,
                                           bool applyGate) {
    const float skew[3][3] = {
        {  0.0f,         -predicted[2],  predicted[1] },
        {  predicted[2],  0.0f,         -predicted[0] },
        { -predicted[1],  predicted[0],  0.0f         }
    };

    int fusedCount = 0;
    for (int axis = 0; axis < 3; axis++) {
        const float innovation = measured[axis] - predicted[axis];
        if (_sequentialScalarUpdate(skew[axis], innovation, R_noise, stats, applyGate)) {
            fusedCount++;
        }
    }
    return fusedCount;
}

// =============================================================================
// BƯỚC 2: updateAccel — Cập nhật tư thế qua gia tốc kế (500Hz)
// =============================================================================
bool ESEKF_Attitude::updateAccel(float ax_g, float ay_g, float az_g) {
    if (_invertAccelZ) az_g = -az_g;

    const float accelNorm_g = sqrtf(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
    if (accelNorm_g < _params.accelGateLow_g || accelNorm_g > _params.accelGateHigh_g) {
        _diag.accelHardGateRejects++;
        return false;
    }

    const float deviationFrom1g = accelNorm_g - 1.0f;
    const float R_adapt = R_accel * (1.0f + _params.accelAdaptGain * deviationFrom1g * deviationFrom1g);

    const float invNorm = 1.0f / accelNorm_g;
    const float measuredDir[3] = { ax_g * invNorm, ay_g * invNorm, az_g * invNorm };

    float predictedGravityDir[3];
    gravityInBodyFrame(q, predictedGravityDir);

    const int fusedCount = _fuseVectorMeasurement(measuredDir, predictedGravityDir,
                                                  R_adapt, _diag.accel, true);
    if (fusedCount > 0) {
        _injectAndReset();
        return true;
    }
    return false;
}

// =============================================================================
// BƯỚC 3: updateMag — Cập nhật Yaw (10Hz) có lọc nhiễu dòng điện & Anti-Lockout
// =============================================================================
bool ESEKF_Attitude::updateMag(float mx_raw, float my_raw, float mz_raw,
                               float gyroZ_dps, uint32_t now_ms) {
    const float magNorm = sqrtf(mx_raw*mx_raw + my_raw*my_raw + mz_raw*mz_raw);
    if (magNorm < QM_NORM_EPS) return false;

    // Lấy góc Roll, Pitch, Yaw hiện tại từ Quaternion của EKF
    float roll_deg, pitch_deg, yaw_deg;
    quatToEuler(q, roll_deg, pitch_deg, yaw_deg);
    const float roll_rad  = roll_deg  * QM_DEG2RAD;
    const float pitch_rad = pitch_deg * QM_DEG2RAD;

    // Chiếu vector từ trường 3D lên mặt phẳng ngang (Tilt Compensation ZYX)
    const float cosR = cosf(roll_rad),  sinR = sinf(roll_rad);
    const float cosP = cosf(pitch_rad), sinP = sinf(pitch_rad);

    const float xHoriz = mx_raw * cosP + my_raw * sinP * sinR + mz_raw * sinP * cosR;
    const float yHoriz = my_raw * cosR - mz_raw * sinR;

    if (fabsf(xHoriz) < QM_NORM_EPS && fabsf(yHoriz) < QM_NORM_EPS) return false;

    // Góc Yaw thực tế đo từ la bàn theo hệ FLU tay phải (+Yaw = CCW = -heading_cw)
    const float measYaw_cw_rad = atan2f(-yHoriz, xHoriz);
    float measYaw_rad = -measYaw_cw_rad;
    while (measYaw_rad >=  QM_PI) measYaw_rad -= 2.0f * QM_PI;
    while (measYaw_rad <  -QM_PI) measYaw_rad += 2.0f * QM_PI;

    // 1. NẾU VỪA KHỞI ĐỘNG HOẶC VỪA CALIB XONG (!_magRefValid):
    // Ép (Snap) góc Yaw của Quaternion nhảy tức thì về đúng góc la bàn ngay lập tức!
    if (!_magRefValid) {
        eulerToQuat(roll_rad, pitch_rad, measYaw_rad, q);
        quatNormalize(q);

        gyroBias[2]          = 0.0f; // Xóa sạch trôi Gyro Z tích lũy lúc xoay calib
        _magExpectedNorm     = magNorm;
        _magRefValid         = true;
        _isCompassActive     = true;
        _magRejectCount      = 0;
        _compassLastUpdateMs = now_ms;
        _lastMagFuseMs       = now_ms;
        return true;
    }

    // 2. SPIN GATE đặt TRƯỚC bộ giới hạn 10Hz để không bỏ lọt cú xoay nhanh giữa hai nhịp 100ms
    if (fabsf(gyroZ_dps) > _params.spinThreshold_dps) {
        _diag.magBlockedBySpinGate++;
        _spinLastDetectMs = now_ms;
        return false;
    }
    if ((now_ms - _spinLastDetectMs) < _params.settleDelay_ms) {
        return false;
    }

    // 3. Giới hạn tần số cập nhật 10Hz (100ms) & Tilt Gate (<= 35 độ)
    if ((now_ms - _lastMagFuseMs) < _params.magFuseMinDt_ms) return false;
    _lastMagFuseMs = now_ms;

    if (fabsf(roll_deg) > 35.0f || fabsf(pitch_deg) > 35.0f) {
        return false;
    }

    // 4. LỌC NHIỄU DÒNG ĐIỆN ESC THÍCH NGHI (KHÔNG BAO GIỜ BỊ KHÓA CHẾT):
    float R_mag_adapt = R_mag;
    if (_magExpectedNorm > 10.0f) {
        const float normRatio = fabsf(magNorm - _magExpectedNorm) / _magExpectedNorm;

        // Luôn cho phép _magExpectedNorm thích nghi chậm với dòng điện Hover thực tế
        _magExpectedNorm = 0.98f * _magExpectedNorm + 0.02f * magNorm;

        // Nếu gai nhiễu từ trường đột biến cực lớn (> 65%) -> Bỏ qua mẫu nhưng vẫn đếm Anti-Lockout
        if (normRatio > 0.65f) {
            _diag.mag.rejected++;
            if (++_magRejectCount >= 15) {
                P[2][2] = (P[2][2] + 0.05f > 1.0f) ? 1.0f : (P[2][2] + 0.05f);
                _magExpectedNorm = magNorm; // Đồng bộ lại nền từ trường mới
                _magRejectCount  = 0;
            }
            return false;
        }

        // Tăng phương sai thích nghi theo dòng tải và góc nghiêng:
        // Dòng điện lớn -> Kalman Gain tự co nhỏ lại để chống giật góc Yaw,
        // nhưng vẫn giữ liên kết mềm để triệt tiêu trôi Gyro Z (chống Toilet Bowling)!
        const float tiltRatio = (fabsf(roll_deg) + fabsf(pitch_deg)) / 35.0f;
        R_mag_adapt = R_mag * (1.0f + 25.0f * normRatio * normRatio + 5.0f * tiltRatio * tiltRatio);
    } else {
        _magExpectedNorm = magNorm;
    }

    // 5. Tính độ lệch góc Yaw (Innovation) bọc biên chuẩn [-PI, +PI]
    const float predYaw_rad = yaw_deg * QM_DEG2RAD;
    float innovYaw_rad = measYaw_rad - predYaw_rad;
    while (innovYaw_rad >=  QM_PI) innovYaw_rad -= 2.0f * QM_PI;
    while (innovYaw_rad <  -QM_PI) innovYaw_rad += 2.0f * QM_PI;

    // 6. Cập nhật vô hướng với Jacobian Euler chính xác H_yaw = [0, sin(roll)/cos(pitch), cos(roll)/cos(pitch)]
    const float invCosP = (cosP > 0.5f) ? (1.0f / cosP) : 2.0f;
    const float H_yaw[3] = { 0.0f, sinR * invCosP, cosR * invCosP };
    _isCompassActive = _sequentialScalarUpdate(H_yaw, innovYaw_rad, R_mag_adapt, _diag.mag, true);

    if (_isCompassActive) {
        _magRejectCount = 0;
        // Tiêm phần hiệu chỉnh Yaw bằng phép nhân TRÁI quanh trục Z thế giới: q_new = q_z(dpsi) ⊗ q
        // Đảm bảo ΔRoll = 0, ΔPitch = 0 tuyệt đối ở mọi góc nghiêng!
        const float dpsi = H_yaw[0] * errorState[IDX_ATTITUDE_ERR]
                         + H_yaw[1] * errorState[IDX_ATTITUDE_ERR + 1]
                         + H_yaw[2] * errorState[IDX_ATTITUDE_ERR + 2];
        const float halfDpsi = 0.5f * dpsi;
        const float dqWorld[4] = { cosf(halfDpsi), 0.0f, 0.0f, sinf(halfDpsi) };
        float q_new[4];
        quatMultiply(dqWorld, q, q_new);
        quatNormalize(q_new);
        q[0] = q_new[0]; q[1] = q_new[1]; q[2] = q_new[2]; q[3] = q_new[3];

        // Tiêm & kẹp biên gyroBias (±10 deg/s) chống phân kỳ vào Rate PID
        constexpr float MAX_GYRO_BIAS_RADPS = 10.0f * QM_DEG2RAD;
        for (int i = 0; i < 3; i++) {
            float b = gyroBias[i] + errorState[IDX_GYRO_BIAS + i];
            if (b >  MAX_GYRO_BIAS_RADPS) b =  MAX_GYRO_BIAS_RADPS;
            if (b < -MAX_GYRO_BIAS_RADPS) b = -MAX_GYRO_BIAS_RADPS;
            gyroBias[i] = b;
        }
        for (int i = 0; i < 6; i++) errorState[i] = 0.0f;

        _compassLastUpdateMs = now_ms;
        return true;
    } else {
        // Cơ chế Anti-Lockout khi bị Chi-squared Gate từ chối liên tiếp >= 10 lần (~1s)
        if (++_magRejectCount >= 10) {
            P[2][2] += 0.10f;
            if (P[2][2] > 1.0f) P[2][2] = 1.0f;
            _magRejectCount = 0;
        }
    }

    return false;
}

// =============================================================================
// _injectAndReset — Bàn giao sai số 6 chiều vào trạng thái thực tế và xóa về 0
// =============================================================================
void ESEKF_Attitude::_injectAndReset() {
    const float deltaTheta_rad[3] = { errorState[IDX_ATTITUDE_ERR],
                                      errorState[IDX_ATTITUDE_ERR + 1],
                                      errorState[IDX_ATTITUDE_ERR + 2] };
    quatBoxPlus(q, deltaTheta_rad);
    quatNormalize(q);

    constexpr float MAX_GYRO_BIAS_RADPS = 10.0f * QM_DEG2RAD;
    for (int i = 0; i < 3; i++) {
        float b = gyroBias[i] + errorState[IDX_GYRO_BIAS + i];
        if (b >  MAX_GYRO_BIAS_RADPS) b =  MAX_GYRO_BIAS_RADPS;
        if (b < -MAX_GYRO_BIAS_RADPS) b = -MAX_GYRO_BIAS_RADPS;
        gyroBias[i] = b;
    }

    for (int i = 0; i < 6; i++) errorState[i] = 0.0f;
}

void ESEKF_Attitude::getEulerDeg(float &roll_deg, float &pitch_deg, float &yaw_deg) const {
    quatToEuler(q, roll_deg, pitch_deg, yaw_deg);
}
