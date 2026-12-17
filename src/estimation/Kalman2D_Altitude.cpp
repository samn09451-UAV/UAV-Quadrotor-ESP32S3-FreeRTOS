#include "Kalman2D_Altitude.h"

Kalman2D_Altitude::Kalman2D_Altitude(float q_accel, float r_baro) {
    z = 0.0f; 
    v = 0.0f;
    
    P00 = 1.0f; P01 = 0.0f;
    P10 = 0.0f; P11 = 1.0f;
    
    Q_accel = q_accel;
    R_baro = r_baro;
}

void Kalman2D_Altitude::predict(float accelZ, float dt) {
    // 1. Dự báo Độ cao & Vận tốc bằng gia tốc dọc IMU (500Hz)
    z = z + (v * dt) + (0.5f * accelZ * dt * dt);
    v = v + (accelZ * dt); 

    // 2. Gia tăng sự bất định của Ma trận hiệp phương sai P (2x2) theo dt * Q_accel
    P00 = P00 + dt * (P10 + P01) + (dt * dt * P11) + (Q_accel * dt);
    P01 = P01 + dt * P11;
    P10 = P10 + dt * P11;
    P11 = P11 + (Q_accel * dt);
}

void Kalman2D_Altitude::update(float baroAlt_m) {
    // 1. Tính độ lệch Innovation y giữa áp kế thực tế và độ cao dự báo
    float y = baroAlt_m - z; 

    // 2. Tính hệ số Kalman Gain K: S = P00 + R_baro
    // R_baro lớn -> Tin tưởng dự báo IMU mượt (tăng Precision), K0 nhỏ.
    // R_baro nhỏ -> Kéo nhanh theo Áp kế (tăng Accuracy), K0 lớn.
    float S = P00 + R_baro; 
    
    float K0 = P00 / S; // Gain độ cao
    float K1 = P10 / S; // Gain vận tốc 

    // 3. Hiệu chỉnh trạng thái z và v
    z = z + (K0 * y);
    v = v + (K1 * y); 

    // 4. Thu hẹp ma trận hiệp phương sai sai số P sau hiệu chỉnh (Tăng Precision)
    float P00_temp = P00;
    float P01_temp = P01;
    P00 = P00 - (K0 * P00_temp);
    P01 = P01 - (K0 * P01_temp);
    P10 = P10 - (K1 * P00_temp);
    P11 = P11 - (K1 * P01_temp);

    // Ép đối xứng tránh trôi số lẻ float
    float P_sym = (P01 + P10) * 0.5f;
    P01 = P_sym;
    P10 = P_sym;
}

void Kalman2D_Altitude::update(float z_meas, float r_meas) {
    // 1. Độ lệch Innovation y giữa giá trị đo dung hợp và độ cao dự báo
    float y = z_meas - z; 

    // 2. Tính hệ số Kalman Gain K theo phương sai nhiễu đo lường R động
    float S = P00 + r_meas; 
    float K0 = P00 / S; // Gain độ cao
    float K1 = P10 / S; // Gain vận tốc 

    // 3. Hiệu chỉnh trạng thái z và v
    z = z + (K0 * y);
    v = v + (K1 * y); 

    // 4. Thu hẹp ma trận hiệp phương sai sai số P sau hiệu chỉnh
    float P00_temp = P00;
    float P01_temp = P01;
    P00 = P00 - (K0 * P00_temp);
    P01 = P01 - (K0 * P01_temp);
    P10 = P10 - (K1 * P00_temp);
    P11 = P11 - (K1 * P01_temp);

    // Ép đối xứng tránh trôi số lẻ float
    float P_sym = (P01 + P10) * 0.5f;
    P01 = P_sym;
    P10 = P_sym;
}

float Kalman2D_Altitude::getAltitude() { 
    return z; 
}

float Kalman2D_Altitude::getVelocity() { 
    return v; 
}

void Kalman2D_Altitude::reset() {
    z = 0.0f;
    v = 0.0f;
    P00 = 1.0f; P01 = 0.0f;
    P10 = 0.0f; P11 = 1.0f;
}