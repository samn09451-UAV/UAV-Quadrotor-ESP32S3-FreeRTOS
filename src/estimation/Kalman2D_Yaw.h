#ifndef KALMAN_2D_YAW_H
#define KALMAN_2D_YAW_H

#include <Arduino.h>

// HẰNG SỐ ĐIỀU CHỈNH CỬA SỔ ADAPTIVE COMPASS GATE
#define SPIN_RATE_THRESHOLD      30.0f  // deg/s - Tốc độ xoay tối thiểu coi là xoay nhanh
#define COMPASS_SETTLE_DELAY_MS  300    // ms - Chờ từ trường lắng xuống sau khi dừng xoay
#define COMPASS_BLACKOUT_MAX_MS  2000   // ms - Thời gian la bàn bị tắt tối đa trước khi cưỡng bức kìm trôi
#define COMPASS_FORCE_STEP_DEG   45.0f  // deg - Ngưỡng kìm trôi mỗi bước cưỡng bức

// Bộ lọc Kalman 2D ước lượng Góc Yaw và Sai số trôi Gyro Z Bias (_gyroBias)
// - Accuracy (Độ chính xác): Loại bỏ trôi góc Gyro Z theo thời gian bằng cách ước lượng Gyro Bias và kéo theo la bàn.
// - Precision (Độ chụm): Nén nhiễu từ trường ngẫu nhiên R_compass, giữ góc Yaw siêu mượt phẳng khi nhào lộn/nghiêng phanh.
class Kalman2DYaw {
public:
    // Khởi tạo nhận nhiễu Gyro, nhiễu tốc độ trôi Gyro Bias và nhiễu La bàn Compass
    Kalman2DYaw(float gyroNoise, float gyroBiasNoise, float compassNoise);

    // Cập nhật trạng thái góc Yaw với dữ liệu từ trường 3D đã bù nghiêng lượng giác Roll/Pitch
    float update(float gyroZRate, float magX, float magY, float magZ,
                 float rollDeg, float pitchDeg, float dt);

    // Lấy góc Yaw ước lượng mượt (độ) - High Accuracy & Precision
    float getYaw()             const;
    
    // Lấy trôi lệch Bias ước lượng của Gyro Z (deg/s) - High Accuracy Bias Estimation
    float getGyroBias()        const;
    
    // Lấy trạng thái La bàn đang hoạt động (true) hay chạy thuần Gyro (false)
    bool  getIsCompassActive() const;
    
    void  setYaw(float yawDeg);
    void  setQR(float gyroNoise, float compassNoise);

private:
    float    _yaw;           // Trạng thái 1: Góc Yaw ước lượng (độ)
    float    _gyroBias;      // Trạng thái 2: Sai số trôi tích lũy Gyro Z (deg/s)
    bool     _isInitialized; // Cờ khởi tạo mốc la bàn ban đầu

    uint32_t _spinLastDetectMs;    // Mốc thời gian phát hiện xoay nhanh
    uint32_t _compassLastUpdateMs; // Mốc thời gian la bàn cập nhật Kalman gần nhất
    bool     _isCompassActive;     // Trạng thái khóa la bàn

    float _P_cov[2][2];  // Ma trận hiệp phương sai sai số 2x2 (P00: góc Yaw, P11: Gyro Bias)

    float _Q_gyro;       // Phương sai nhiễu hệ thống Gyro Z
    float _Q_gyroBias;   // Phương sai nhiễu tốc độ trôi Bias
    float _R_compass;    // Phương sai nhiễu đo lường La bàn (Measurement Noise R - Quy định Precision)
};

#endif // KALMAN_2D_YAW_H
