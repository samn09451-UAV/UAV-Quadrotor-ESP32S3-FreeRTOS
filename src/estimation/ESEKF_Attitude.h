#ifndef ESEKF_ATTITUDE_H
#define ESEKF_ATTITUDE_H

/**
 * @file  ESEKF_Attitude.h
 *   Error-State EKF 6 trạng thái (chuẩn ArduPilot NavEKF3 rút gọn) ước lượng
 *   tư thế 3D (Roll, Pitch, Yaw) và Gyro Bias 3 trục.
 *   (Hard-Iron & Soft-Iron của La bàn sử dụng kết quả Calib Sphere Fit từ Flash NVS).
 */

#include <math.h>
#include <stdint.h>
#include "QuatMath.h"

#define ESEKF_SPIN_THRESHOLD_DPS    30.0f   // deg/s - Khóa la bàn khi quay nhanh
#define ESEKF_SETTLE_DELAY_MS       300     // ms - Chờ từ trường lắng sau khi dừng xoay
#define ESEKF_BLACKOUT_MAX_MS       2000    // ms - Giới hạn tắt la bàn tối đa
#define ESEKF_INNOV_GATE            25.0f   // Chi-squared 5-sigma (ArduPilot default = 25)
#define ESEKF_MAG_FUSE_MIN_DT_MS    100     // ms (100ms = 10Hz)

struct ESEKF_Params {
    // ── NHÓM A: nhiễu Q và R ────────────────────────────────────────────────
    float gyroNoiseArw_degPerSqrtS   = 0.5f;
    float accelNoise_g               = 0.1f;
    float magNoise_norm              = 0.05f;
    float gyroBiasWalk_dpsPerSqrtS   = 0.003f;
    float magBiasWalk_normPerSqrtS   = 0.001f; // Giữ lại để tương thích cấu trúc tham số

    // ── NHÓM B: bất định ban đầu của P (chỉ tác dụng ở reset()) ────────────
    float initAttitudeSigma_deg      = 2.0f;
    float initGyroBiasSigma_dps      = 0.5f;
    float initMagBiasSigma_norm      = 0.1f;

    // ── NHÓM C: gate và ngưỡng bảo vệ ───────────────────────────────────────
    float    accelGateLow_g          = 0.6f;
    float    accelGateHigh_g         = 1.4f;
    float    accelAdaptGain          = 50.0f;
    float    innovationGate          = ESEKF_INNOV_GATE;
    float    spinThreshold_dps       = ESEKF_SPIN_THRESHOLD_DPS;
    uint32_t settleDelay_ms          = ESEKF_SETTLE_DELAY_MS;
    uint32_t blackoutMax_ms          = ESEKF_BLACKOUT_MAX_MS;
    uint32_t magFuseMinDt_ms         = ESEKF_MAG_FUSE_MIN_DT_MS;
    float    magBiasLimit_norm       = 0.5f;
};

struct ESEKF_MeasurementStats {
    uint32_t accepted          = 0;
    uint32_t rejected          = 0;
    float    lastInnovation    = 0.0f;
    float    lastInnovationVar = 0.0f;
    float    lastNis           = 0.0f;
    float    meanNis           = 0.0f;

    float rejectRatio() const {
        const uint32_t total = accepted + rejected;
        return (total == 0) ? 0.0f : (float)rejected / (float)total;
    }
};

struct ESEKF_Diagnostics {
    ESEKF_MeasurementStats accel;
    ESEKF_MeasurementStats mag;
    uint32_t accelHardGateRejects = 0;
    uint32_t magBlockedBySpinGate = 0;
};

class ESEKF_Attitude {
public:
    explicit ESEKF_Attitude(const ESEKF_Params& params = ESEKF_Params());

    ESEKF_Attitude(float sigmaGyroArw_degPerSqrtS,
                   float sigmaAccel_g              = 0.08f,
                   float sigmaBiasGyro_dpsPerSqrtS = 0.003f,
                   float sigmaBiasMag_normPerSqrtS = 0.001f,
                   float sigmaMag_norm             = 0.05f);

    // ── THAM SỐ & CHẨN ĐOÁN ─────────────────────────────────────────────────
    void setParams(const ESEKF_Params& params);
    const ESEKF_Params& getParams() const { return _params; }
    const ESEKF_Diagnostics& getDiagnostics() const { return _diag; }
    void resetDiagnostics() { _diag = ESEKF_Diagnostics(); }

    // Đọc đường chéo của P (6 trạng thái: [0..2] góc rad², [3..5] gyro bias (rad/s)²)
    void getCovarianceDiag(float diag6[6]) const {
        for (int i = 0; i < 6; i++) diag6[i] = P[i][i];
    }

    // ── VÒNG ĐỜI BỘ LỌC ─────────────────────────────────────────────────────
    void initAttitude(float ax_g, float ay_g, float az_g,
                      float mx_raw = 0.0f, float my_raw = 0.0f, float mz_raw = 0.0f,
                      float declination_deg = 0.0f);

    void setMagReference(float mx_ned, float my_ned, float mz_ned);

    void predict(float gx_radps, float gy_radps, float gz_radps, float dt_s);

    bool updateAccel(float ax_g, float ay_g, float az_g);

    bool updateMag(float mx_raw, float my_raw, float mz_raw,
                   float gyroZ_dps, uint32_t now_ms);

    // ── XUẤT DỮ LIỆU ────────────────────────────────────────────────────────
    void getEulerDeg(float &roll_deg, float &pitch_deg, float &yaw_deg) const;

    void getQuaternion(float q_out[4]) const {
        q_out[0] = q[0]; q_out[1] = q[1]; q_out[2] = q[2]; q_out[3] = q[3];
    }

    void getGyroBias(float &gyroBiasX_radps, float &gyroBiasY_radps, float &gyroBiasZ_radps) const {
        gyroBiasX_radps = gyroBias[0];
        gyroBiasY_radps = gyroBias[1];
        gyroBiasZ_radps = gyroBias[2];
    }

    void getMagBias(float &magBiasX_norm, float &magBiasY_norm, float &magBiasZ_norm) const {
        magBiasX_norm = magHardIronBias[0];
        magBiasY_norm = magHardIronBias[1];
        magBiasZ_norm = magHardIronBias[2];
    }

    bool isMagActive() const { return _isCompassActive; }

    // ── CẤU HÌNH NHANH ──────────────────────────────────────────────────────
    void setAccelGate(float gateLow_g, float gateHigh_g) {
        if (gateLow_g < gateHigh_g) {
            _params.accelGateLow_g = gateLow_g; _params.accelGateHigh_g = gateHigh_g;
        }
    }

    void setAccelInvertZ(bool invert) { _invertAccelZ = invert; }

    void setNoiseParams(float sigmaGyroArw_degPerSqrtS,
                        float sigmaAccel_g,
                        float sigmaBiasGyro_dpsPerSqrtS,
                        float sigmaBiasMag_normPerSqrtS = 0.001f,
                        float sigmaMag_norm             = 0.05f);

    void reset();

private:
    ESEKF_Params _params;

    // ── Nominal state ──
    float q[4];                 // Quaternion tư thế [q0, q1, q2, q3]
    float gyroBias[3];          // Gyro bias ước lượng (rad/s)
    float magHardIronBias[3];   // Giữ biến = 0 để tương thích API

    // ── Error state 6 chiều: [dθx, dθy, dθz, dbgx, dbgy, dbgz] ──
    float errorState[6];

    // ── Ma trận hiệp phương sai 6x6 ──
    float P[6][6];

    // ── Phương sai nhiễu ──
    float Q_gyro;
    float Q_bias_g;
    float Q_bias_m;
    float R_accel;
    float R_mag;

    bool  _invertAccelZ;

    // ── Trạng thái La bàn & Chống nhiễu / Anti-Lockout ──
    float    _magRefNED[3];         // Từ trường chuẩn trong hệ NED (chuẩn hóa)
    float    _magExpectedNorm;      // Biên độ từ trường chuẩn để lọc nhiễu dòng điện ESC
    uint8_t  _magRejectCount;       // Bộ đếm chống khóa chết (Anti-Lockout)
    bool     _magRefValid;
    bool     _isCompassActive;
    uint32_t _spinLastDetectMs;
    uint32_t _compassLastUpdateMs;
    uint32_t _lastMagFuseMs;

    float _gyroUnbiased[3];
    ESEKF_Diagnostics _diag;

    void _recomputeNoiseVariances();
    void _propagateNominal(float wx_radps, float wy_radps, float wz_radps, float dt_s);
    void _propagateCovariance(float dt_s);
    void _applyStateTransition(float dt_s);
    void _addProcessNoise(float dt_s);
    void _enforceSymmetryAndPositivity();

    bool _sequentialScalarUpdate(const float Hrow[3], float innovation, float R_noise,
                                 ESEKF_MeasurementStats& stats, bool applyGate = true);

    int  _fuseVectorMeasurement(const float measured[3], const float predicted[3],
                                float R_noise, ESEKF_MeasurementStats& stats,
                                bool applyGate = true);

    void _injectAndReset();
};

#endif // ESEKF_ATTITUDE_H
