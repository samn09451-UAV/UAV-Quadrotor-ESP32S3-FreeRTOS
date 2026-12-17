#include "Kalman1D.h"

Kalman1D::Kalman1D(float Gyro, float Accel) {
    // Phương sai (Variance) = Bình phương độ lệch chuẩn (Sigma^2)
    // Q nhỏ -> Tin tưởng tích phân Gyro mượt mịn (Tăng Precision)
    // R nhỏ -> Tin tưởng gia tốc kế kéo mốc phẳng tuyệt đối (Tăng Accuracy)
    Q = Gyro * Gyro; 
    R = Accel * Accel; 
    
    angle = 0.0f; 
    P = 2.0f; // Khởi tạo độ bất định sai số P ban đầu
}

void Kalman1D::setQR(float Gyro, float Accel) {
    Q = Gyro * Gyro;
    R = Accel * Accel;
}

void Kalman1D::setQ(float Gyro) {
    Q = Gyro * Gyro;
}

void Kalman1D::setR(float Accel) {
    R = Accel * Accel;
}

float Kalman1D::update(float gyroRate, float accelAngle, float dt) {
    // BƯỚC 1: DỰ BÁO (PREDICT)
    // Tích phân vận tốc góc Gyro: angle = angle + gyro * dt
    angle = angle + (gyroRate * dt);
 
    // Gia tăng độ bất định P theo thời gian do trôi tích phân Gyro
    P = P + (dt * dt * Q);
 
    // BƯỚC 2: HIỆU CHỈNH (UPDATE)
    // Hệ số Kalman Gain: K = P / (P + R)
    // K quyết định tỷ lệ dung hợp để đạt tối ưu cả Accuracy (Độ chính xác) và Precision (Độ chụm)
    float K = P / (P + R);
 
    // Cập nhật góc tối ưu dựa vào độ lệch giữa góc đo từ Gia tốc kế và góc dự báo
    angle = angle + K * (accelAngle - angle);
 
    // Cập nhật thu hẹp ma trận bất định P = (1 - K) * P (Tăng Precision cho chu kỳ sau)
    P = (1.0f - K) * P;
 
    return angle; // Trả về góc siêu mượt phục vụ PID
}

float Kalman1D::getAngle() {
    return angle;
}