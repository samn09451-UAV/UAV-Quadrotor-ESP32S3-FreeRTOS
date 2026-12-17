#ifndef ATTITUDE_ESTIMATOR_H
#define ATTITUDE_ESTIMATOR_H

#include <Arduino.h>
#include "Kalman1D.h"
#include "Kalman2D_Yaw.h"
#include "../control/Filters.h"

// Bộ ước lượng thái độ máy bay (Roll, Pitch, Yaw) dung hợp dữ liệu IMU 6 trục và La bàn.
// - Accuracy (Độ chính xác): Loại bỏ drift và bias tích lũy của Gyroscope bằng vector trọng lực Accel và từ trường Compass.
// - Precision (Độ chụm): Nén phương sai nhiễu rung cơ học bằng bộ lọc LPF PT1 và thuật toán lọc Kalman.
class AttitudeEstimator {
private:
    // Bộ lọc thông thấp LPF PT1 khử nhiễu dải tần cao từ động cơ (tăng Precision)
    LowPassFilterPT1 _gyroXFilter;
    LowPassFilterPT1 _gyroYFilter;
    LowPassFilterPT1 _gyroZFilter;
    
    LowPassFilterPT1 _accelXFilter;
    LowPassFilterPT1 _accelYFilter;
    LowPassFilterPT1 _accelZFilter;

    // Các bộ lọc Kalman con ước lượng từng trục thái độ
    Kalman1D _kalmanRoll;
    Kalman1D _kalmanPitch;
    Kalman2DYaw _kalmanYaw;

    // Bộ nhớ đệm lưu dữ liệu đã lọc LPF PT1
    float _fgx, _fgy, _fgz;
    float _fax, _fay, _faz;

    // Kết quả góc đầu ra sau khi hợp nhất dữ liệu (High Accuracy & Precision)
    float _roll;
    float _pitch;
    float _yaw;

public:
    // Khởi tạo các bộ lọc Kalman với thông số nhiễu Q và R
    AttitudeEstimator();

    // Cập nhật trạng thái góc nghiêng 3D theo chu kỳ dt
    void update(float gx, float gy, float gz, 
                float ax, float ay, float az, 
                float mx, float my, float mz, 
                float dt);

    // Lấy góc Roll đã lọc mượt (độ)
    float getRoll() const  { return _roll; }
    
    // Lấy góc Pitch đã lọc mượt (độ)
    float getPitch() const { return _pitch; }
    
    // Lấy góc Yaw đã lọc mượt (độ)
    float getYaw() const   { return _yaw; }
    
    // Lấy trôi lệch Bias tích lũy của Gyro Z (đơn vị: deg/s)
    float getGyroBiasZ() const { return _kalmanYaw.getGyroBias(); }

    // Lấy dữ liệu cảm biến sau lọc thông thấp PT1
    float getFilteredGyroX() const { return _fgx; }
    float getFilteredGyroY() const { return _fgy; }
    float getFilteredGyroZ() const { return _fgz; }
    float getFilteredAccelX() const { return _fax; }
    float getFilteredAccelY() const { return _fay; }
    float getFilteredAccelZ() const { return _faz; }
};

#endif // ATTITUDE_ESTIMATOR_H
