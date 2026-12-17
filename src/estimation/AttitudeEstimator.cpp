#include "AttitudeEstimator.h"
#include "../config/Config.h" // Nạp cấu hình phương sai nhiễu KALMAN_GYRO, KALMAN_ACCEL...

AttitudeEstimator::AttitudeEstimator()
    : _kalmanRoll(KALMAN_GYRO, KALMAN_ACCEL),
      _kalmanPitch(KALMAN_GYRO, KALMAN_ACCEL),
      _kalmanYaw(KALMAN_YAW_GYRO_NOISE, KALMAN_YAW_BIAS_NOISE, KALMAN_YAW_COMPASS_NOISE),
      _fgx(0.0f), _fgy(0.0f), _fgz(0.0f),
      _fax(0.0f), _fay(0.0f), _faz(0.0f),
      _roll(0.0f), _pitch(0.0f), _yaw(0.0f) {}

void AttitudeEstimator::update(float gx, float gy, float gz, 
                               float ax, float ay, float az, 
                               float mx, float my, float mz, 
                               float dt) {
    // 1. Lọc thông thấp LPF PT1 giảm nhiễu
    _gyroXFilter.setCutoffFrequency(GYRO_CUTOFF_FREQ, dt);
    _gyroYFilter.setCutoffFrequency(GYRO_CUTOFF_FREQ, dt);
    _gyroZFilter.setCutoffFrequency(GYRO_CUTOFF_FREQ, dt);
    _accelXFilter.setCutoffFrequency(ACCEL_CUTOFF_FREQ, dt);
    _accelYFilter.setCutoffFrequency(ACCEL_CUTOFF_FREQ, dt);
    _accelZFilter.setCutoffFrequency(ACCEL_CUTOFF_FREQ, dt);

    _fgx = _gyroXFilter.update(gx);
    _fgy = _gyroYFilter.update(gy);
    _fgz = _gyroZFilter.update(gz);
    _fax = _accelXFilter.update(ax);
    _fay = _accelYFilter.update(ay);
    _faz = _accelZFilter.update(az);

    // 2. Tính góc Roll/Pitch tĩnh từ gia tốc kế (Dùng trọng lực g làm mốc chuẩn)
    float accelRoll  = atan2f(_fay, sqrtf(_fax * _fax + _faz * _faz)) * (180.0f / PI);
    float accelPitch = atan2f(-_fax, sqrtf(_fay * _fay + _faz * _faz)) * (180.0f / PI);

    // 3. Dung hợp Kalman 1D cho Roll và Pitch (Đạt tối ưu cả Accuracy và Precision)
    _roll  = _kalmanRoll.update(_fgx, accelRoll, dt);
    _pitch = _kalmanPitch.update(_fgy, accelPitch, dt);

    // 4. Dung hợp Kalman 2D cho Yaw (Khử trôi Bias Gyro Z và bù nghiêng 3D theo góc Roll/Pitch)
    _yaw = _kalmanYaw.update(_fgz, mx, my, mz, _roll, _pitch, dt);
}
