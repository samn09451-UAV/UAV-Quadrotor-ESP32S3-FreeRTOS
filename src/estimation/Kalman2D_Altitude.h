#ifndef KALMAN2D_ALTITUDE_H
#define KALMAN2D_ALTITUDE_H

// Bộ lọc Kalman 2D ước lượng Độ cao (z) và Vận tốc dọc (v) từ Áp kế BMP388 và Gia tốc Z IMU.
// - Accuracy (Độ chính xác): Loại bỏ hoàn toàn hiện tượng trôi độ cao do tích phân gia tốc bằng mốc áp suất BMP388.
// - Precision (Độ chụm): Triệt tiêu dao động phương sai nhiễu ngẫu nhiên R_baro, thu được vận tốc dọc ít nhiễu cho AltHold.
class Kalman2D_Altitude {
private:
    float z; // Trạng thái 1: Độ cao ước lượng (m)
    float v; // Trạng thái 2: Vận tốc dọc ước lượng (m/s)

    // Ma trận hiệp phương sai sai số P (Kích thước 2x2: P00=vị trí, P11=vận tốc)
    float P00, P01, P10, P11; 
    
    float Q_accel; // Phương sai nhiễu hệ thống từ tích phân gia tốc IMU (Process Noise Q)
    float R_baro;  // Phương sai nhiễu đo lường từ cảm biến áp suất BMP388 (Measurement Noise R - Quy định Precision)

public:
    // Khởi tạo nhận thông số nhiễu Q_accel và R_baro
    Kalman2D_Altitude(float q_accel, float r_baro);
    
    // Đặt lại toàn bộ trạng thái và ma trận hiệp phương sai về ban đầu
    void reset();

    // Bước 1: Dự báo trạng thái bằng gia tốc dọc IMU ở tần số cao 500Hz
    void predict(float accelZ, float dt);
    
    // Bước 2: Hiệu chỉnh trạng thái bằng độ cao Áp kế BMP388 ở tần số 50Hz
    void update(float baroAlt_m);
    
    // Bước 2B: Hiệu chỉnh trạng thái thích nghi bằng độ cao dung hợp và phương sai đo lường R động
    void update(float z_meas, float r_meas);
    
    // Trích xuất độ cao ước lượng sạch (m) - High Accuracy
    float getAltitude();
    
    // Trích xuất vận tốc dọc ước lượng sạch (m/s) - High Precision
    float getVelocity();

    // Cập nhật thông số nhiễu động từ GCS
    void setQ(float q_accel) { Q_accel = q_accel; }
    void setR(float r_baro) { R_baro = r_baro; }
    float getQ() { return Q_accel; }
    float getR() { return R_baro; }
};

#endif // KALMAN2D_ALTITUDE_H