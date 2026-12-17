#ifndef ALT_HOLD_H
#define ALT_HOLD_H

#include <Arduino.h>
#include "../estimation/Kalman2D_Altitude.h"
#include "../config/Config.h"
#include "../config/DebugUtils.h"

// Lớp điều khiển tự động giữ độ cao (AltHold) dung hợp dữ liệu Áp kế và Gia tốc Z
class AltHold {
private:
    Kalman2D_Altitude kalmanZ; // Bộ lọc Kalman 2D ước lượng độ cao z và vận tốc leo v

    // Các biến khởi tạo và tự động học mốc mặt đất
    float accel_z_bias;
    float baro_bias;
    int bias_samples;
    int baro_samples;
    bool bias_done;
    uint32_t last_baro_time;
    uint32_t last_lidar_time;  // Mốc thời gian gói Lidar mới nhất (đảm bảo chỉ cập nhật Kalman đúng nhịp thật 50Hz)
    bool last_armed_state;     // Theo dõi sự kiện gạt cần ARM để chốt mốc mặt đất 0.0m tuyệt đối

    // Các biến điều phối chuyển giao mượt giữa Lidar MT-06 và Áp kế BMP388
    float lidar_blend_ratio;          // Tỷ trọng dùng Lidar [0.0 = 100% Baro ... 1.0 = 100% Lidar], trượt mượt tránh sóng vuông
    float prev_lidar_alt_m;           // Mẫu độ cao Lidar hợp lệ liền trước (m), dùng kiểm tra độ chụm chống nhiễu nắng loạn xạ
    uint8_t lidar_jump_confirm_count; // Bộ đếm xác nhận 15 gói chụm liên tiếp (~0.3s) khi Lidar lệch > 0.60m

    // Các biến cho khâu PID vận tốc đứng (trục Z)
    float climb_speed_error_sum;       // Tích lũy sai số vận tốc leo (khâu I)
    float previous_climb_speed;        // Vận tốc leo chu kỳ trước để tính đạo hàm (khâu D)
    float smooth_vertical_accel_mps2;  // Gia tốc lên/xuống đã lọc mượt 10Hz (m/s²), diệt gai vi phân ở nhịp 500Hz

    // Tự động học mức ga lơ lửng Hover Throttle thực tế của máy bay (ArduPilot style)
    float hover_throttle;        

public:
    AltHold(float q_accel, float r_baro);

    void reset();
    void resetController();
    void requestRecalibrate();

    // Nạp tham số nhiễu Q (AccelZ) và R (Baro) từ GCS ParamManager vào Kalman 2D
    void setKalmanQR(float q_accel, float r_baro);

    // Thuật toán hãm tốc căn bậc hai (SqrtController)
    float sqrtController(float error, float kp, float accel_max);

    // Cập nhật ước lượng độ cao và vận tốc leo từ dữ liệu cảm biến (500Hz)
    // Hỗ trợ dung hợp Lidar MT-06 (đúng timestamp) + BMP388 (Barometer) + Bù nghiêng 3D
    void updateEstimation(float raw_accelZ, float baroAlt_m, uint32_t baroTimestamp, float dt, bool isArmed = false,
                          float lidarDist_m = 0.0f, bool isLidarValid = false, uint32_t lidarTimestamp = 0,
                          float roll_deg = 0.0f, float pitch_deg = 0.0f);

    // Tính toán ga điều khiển độ cao dựa trên tốc độ leo mục tiêu (m/s)
    float updateZController(float target_climb_speed, float dt, float roll_deg = 0.0f, float pitch_deg = 0.0f);

    // Trích xuất độ cao ước lượng sạch (m)
    float getEstimatedAltitude();
    
    // Trích xuất vận tốc leo ước lượng sạch (m/s)
    float getEstimatedVelocity();
    inline float getEstimatedVelocityZ() { return getEstimatedVelocity(); }
    
    bool isBiasDone();
    float getBaroBias();
    float getHoverThrottle();
    void setHoverThrottle(float hover_thr);
};

extern AltHold altHold;

#endif // ALT_HOLD_H