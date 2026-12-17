#ifndef KALMAN_1D_H
#define KALMAN_1D_H

// Bộ lọc Kalman 1D đơn biến kết hợp Gyroscope (động) và Accelerometer (tĩnh).
// - Accuracy (Độ chính xác): Khử sai số trôi góc của Gyro bằng cách kéo góc về mốc trọng lực của Accel.
// - Precision (Độ chụm): Nén phương sai nhiễu rung lắc của Accel bằng tích phân Gyro phẳng mịn.
class Kalman1D {
public:
    // Khởi tạo nhận vào độ lệch chuẩn Gyro (sigma Gyro) và độ lệch chuẩn Accel (sigma Accel)
    Kalman1D(float Gyro, float Accel);
    
    // Thực thi 1 chu kỳ lọc Kalman: Dự báo theo Gyro và Hiệu chỉnh theo Accel
    float update(float gyroRate, float accelAngle, float dt);
    
    // Lấy góc ước lượng hiện tại (độ)
    float getAngle();

    // Cập nhật thông số nhiễu Q và R động từ GCS
    void setQR(float Gyro, float Accel);
    void setQ(float Gyro);
    void setR(float Accel);

private:
    float Q;     // Phương sai nhiễu hệ thống Q = sigma_gyro^2 (độ không tin tưởng vào dự báo Gyro)
    float R;     // Phương sai nhiễu đo lường R = sigma_accel^2 (độ không chụm/nhiễu của Gia tốc kế)
    float angle; // Trạng thái góc ước lượng tối ưu (Kalman Angle)
    float P;     // Ma trận hiệp phương sai sai số P (độ không tin tưởng tích lũy)
};

#endif // KALMAN_1D_H