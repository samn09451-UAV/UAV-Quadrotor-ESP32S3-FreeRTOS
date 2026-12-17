#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <Arduino.h>
#include "../config/Config.h"
#include "Filters.h"

// Giới hạn khâu Tích phân I-term (Anti-Windup) chống tích dồn quá tải công suất ESC
#define IMAX_ROLL 350.0f
#define IMAX_PITCH 350.0f
#define IMAX_YAW 120.0f  // Nâng giới hạn khâu I cho Yaw từ 50.0f lên 120.0f để khóa cứng hướng khi bay gió

// Lớp điều khiển PID kép Cascade 2 vòng cho Drone (Vòng ngoài: Góc Angle 250Hz, Vòng trong: Vận tốc góc Rate 500Hz)
class FlightController {
private:
    // Tích phân tích lũy (I-term) cho Roll, Pitch, Yaw
    float I_term_Roll;  // Tích dồn bù lệch tâm và gió (I-term Roll)
    float pre_gyroX;    // Tốc độ xoay chu kỳ trước phục vụ tính vi phân D-term
    
    float I_term_Pitch; 
    float pre_gyroY;    
    
    float I_term_Yaw;   
    float pre_gyroZ;    
    float targetYaw;    // Góc hướng mũi mục tiêu khóa cứng khi người lái buông cần

    // Bộ lọc thông thấp LPF PT1 dập nhiễu cho khâu D-Term
    LowPassFilterPT1 dtermRollFilter;
    LowPassFilterPT1 dtermPitchFilter;

    // Hàm tạo quỹ đạo hãm tốc căn bậc hai (SqrtController)
    float sqrtController(float error, float kp, float accel_max);

    // Hàm tính toán tự động bù ga theo góc nghiêng (Angle Boost)
    float calculateAngleBoost(float baseThrottle, float currentRoll, float currentPitch);

public:
    FlightController();

    // Tín hiệu xung PWM ngõ ra truyền tới 4 ESC động cơ (Duty Cycle)
    float motor1, motor2, motor3, motor4;

    // Reset bộ tích phân I-term khi buông ga hoặc Disarm
    void resetPID();

    // Đồng bộ góc khóa mũi và xả sạch I-term Yaw khi chuyển chế độ bay (Bumpless Transfer)
    void syncYawTarget(float currentYawDeg, bool resetYawI = true);

    // Vòng lặp điều khiển PID cốt lõi 500Hz (2ms/chu kỳ)
    void update(float targetRoll, float targetPitch, float targetYawRate,
                float currentRoll, float currentPitch, float currentYaw,
                float gyroX, float gyroY, float gyroZ,
                float dt, float baseThrottle, bool applyAngleBoost = true,
                bool isGroundIdle = false);
};

// Đọc và lưu hệ số PID với bộ nhớ Flash NVS
void loadPID();
void savePID();

extern FlightController fc;

#endif // CONTROLLER_H