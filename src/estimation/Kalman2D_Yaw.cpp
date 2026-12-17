#include "Kalman2D_Yaw.h"

Kalman2DYaw::Kalman2DYaw(float gyroNoise, float gyroBiasNoise, float compassNoise) {
    _Q_gyro     = gyroNoise     * gyroNoise;
    _Q_gyroBias = gyroBiasNoise * gyroBiasNoise;
    _R_compass  = compassNoise  * compassNoise;

    _yaw           = 0.0f;
    _gyroBias      = 0.0f;
    _isInitialized = false;

    _spinLastDetectMs    = 0;
    _compassLastUpdateMs = 0;
    _isCompassActive     = false;

    // Ma trận bất định P ban đầu
    _P_cov[0][0] = 5.0f; _P_cov[0][1] = 0.0f;
    _P_cov[1][0] = 0.0f; _P_cov[1][1] = 5.0f;
}

void Kalman2DYaw::setYaw(float yawDeg) {
    _yaw = yawDeg;
    if (_yaw > 180.0f)       _yaw -= 360.0f;
    else if (_yaw < -180.0f) _yaw += 360.0f;
}

float Kalman2DYaw::getYaw()             const { return _yaw; }
float Kalman2DYaw::getGyroBias()        const { return _gyroBias; }
bool  Kalman2DYaw::getIsCompassActive() const { return _isCompassActive; }

void Kalman2DYaw::setQR(float gyroNoise, float compassNoise) {
    _Q_gyro    = gyroNoise    * gyroNoise;
    _R_compass = compassNoise * compassNoise;
}

float Kalman2DYaw::update(float gyroZRate, float magX, float magY, float magZ,
                           float rollDeg, float pitchDeg, float dt) {

    // 1. TÍNH GÓC COMPASS BÙ NGHIÊNG 3D (TILT COMPENSATION - TĂNG ACCURACY)
    float rollRad  = rollDeg  * PI / 180.0f;
    float pitchRad = pitchDeg * PI / 180.0f;

    float cosRoll  = cos(rollRad),  sinRoll  = sin(rollRad);
    float cosPitch = cos(pitchRad), sinPitch = sin(pitchRad);

    // Chiếu vector từ trường 3D về mặt phẳng ngang mặt đất
    float xHoriz = magX * cosPitch + magY * sinPitch * sinRoll + magZ * sinPitch * cosRoll;
    float yHoriz = magY * cosRoll - magZ * sinRoll;

    // Tính heading la bàn theo chuẩn hàng không NED (Bắc = 0 deg, Đông = +90 deg)
    float magHeading = atan2(-yHoriz, xHoriz) * (180.0f / PI);
    if (magHeading < 0.0f)   magHeading += 360.0f;
    if (magHeading > 180.0f) magHeading -= 360.0f;

    // XỬ LÝ KHỞI TẠO LẦN ĐẦU
    if (!_isInitialized) {
        _yaw                 = magHeading;
        _gyroBias            = 0.0f;
        _spinLastDetectMs    = millis();
        _compassLastUpdateMs = millis();
        _isInitialized       = true;
        return _yaw;
    }

    // 2. DỰ ĐOÁN TRẠNG THÁI (PREDICT 500Hz - TĂNG PRECISION)
    float gyroRateUnbiased = gyroZRate - _gyroBias;
    _yaw += gyroRateUnbiased * dt;

    if (_yaw > 180.0f)       _yaw -= 360.0f;
    else if (_yaw < -180.0f) _yaw += 360.0f;

    // Dự đoán ma trận P = A*P*A^T + Q*dt
    float P00_pred = _P_cov[0][0] - dt * (_P_cov[1][0] + _P_cov[0][1])
                   + (dt * dt) * _P_cov[1][1] + _Q_gyro * dt;
    float P01_pred = _P_cov[0][1] - dt * _P_cov[1][1];
    float P10_pred = _P_cov[1][0] - dt * _P_cov[1][1];
    float P11_pred = _P_cov[1][1] + _Q_gyroBias * dt;

    _P_cov[0][0] = P00_pred; _P_cov[0][1] = P01_pred;
    _P_cov[1][0] = P10_pred; _P_cov[1][1] = P11_pred;

    // 3. ADAPTIVE COMPASS GATE (LỌC TỪ TRƯỜNG KHI XOAY NHANH/NGHIÊNG)
    float innovation = magHeading - _yaw;
    if (innovation > 180.0f)       innovation -= 360.0f;
    else if (innovation < -180.0f) innovation += 360.0f;

    bool compassBlackedOutTooLong = (millis() - _compassLastUpdateMs) > COMPASS_BLACKOUT_MAX_MS;

    // Khi xoay nhanh: Khóa la bàn, chạy thuần Gyro mượt mịn (tăng Precision)
    if (fabs(gyroZRate) > SPIN_RATE_THRESHOLD) {
        _spinLastDetectMs = millis();
        _isCompassActive  = false;

        if (compassBlackedOutTooLong) { // Cưỡng bức kìm trôi nếu tắt quá lâu
            float forcedInnovation = constrain(innovation, -COMPASS_FORCE_STEP_DEG, +COMPASS_FORCE_STEP_DEG);
            _yaw += forcedInnovation;

            if (_yaw > 180.0f)       _yaw -= 360.0f;
            else if (_yaw < -180.0f) _yaw += 360.0f;

            _compassLastUpdateMs = millis();
        }

        return _yaw;
    }

    // Vừa dừng xoay: Chờ từ trường lắng xuống (Settling Delay)
    uint32_t timeSinceLastSpin = millis() - _spinLastDetectMs;
    if (timeSinceLastSpin < COMPASS_SETTLE_DELAY_MS) {
        _isCompassActive = false;

        if (compassBlackedOutTooLong) {
            float forcedInnovation = constrain(innovation, -COMPASS_FORCE_STEP_DEG, +COMPASS_FORCE_STEP_DEG);
            _yaw += forcedInnovation;

            if (_yaw > 180.0f)       _yaw -= 360.0f;
            else if (_yaw < -180.0f) _yaw += 360.0f;

            _compassLastUpdateMs = millis();
        }

        return _yaw;
    }

    // Đứng yên ổn định: Cập nhật Kalman La bàn (Hiệu chỉnh Gyro Bias -> Tăng Accuracy tuyệt đối)
    _isCompassActive = true;

    // 4. HIỆU CHỈNH KALMAN (UPDATE)
    float S  = _P_cov[0][0] + _R_compass;
    float K0 = _P_cov[0][0] / S; // Gain cho góc Yaw
    float K1 = _P_cov[1][0] / S; // Gain cho Gyro Bias

    _yaw      += K0 * innovation;
    _gyroBias += K1 * innovation;

    if (_yaw > 180.0f)       _yaw -= 360.0f;
    else if (_yaw < -180.0f) _yaw += 360.0f;

    // Cập nhật ma trận bất định P
    float P00_new = (1.0f - K0) * _P_cov[0][0];
    float P01_new = (1.0f - K0) * _P_cov[0][1];
    float P10_new = _P_cov[1][0] - K1 * _P_cov[0][0];
    float P11_new = _P_cov[1][1] - K1 * _P_cov[0][1];

    _P_cov[0][0] = P00_new; _P_cov[0][1] = P01_new;
    _P_cov[1][0] = P10_new; _P_cov[1][1] = P11_new;

    _compassLastUpdateMs = millis();
    return _yaw;
}
