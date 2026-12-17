#include "ModeStabilize.h"
#include "../../config/Config.h"
#include "../../system/ParamManager.h"
#include "../alt_hold.h"

ModeStabilize modeStabilize;

extern volatile bool isSystemArmed;
extern float currentYaw;

// Cấu hình khi vừa chuyển sang chế độ Stabilize
void ModeStabilize::setupMode() {
    // Chỉ xóa PID khi chưa bay; nếu chuyển về Stabilize trên không phải giữ nguyên targetYaw vừa syncYawTarget()!
    if (!isSystemArmed) {
        fc.resetPID();
    }
}

// Thực thi vòng lặp Stabilize ở tần số 500Hz
void ModeStabilize::run(const RCData& rcData, float roll_est, float pitch_est, 
                        float gyroX, float gyroY, float gyroZ, float dt) {
    float totalThr = 1001.0f;
    bool onGroundIdle = (rcData.throttle < 1030.0f) && (altHold.getEstimatedAltitude() < 0.35f);

    if (rcData.throttle < 1030.0f) {
        totalThr = 1060.0f; // Ga Idle tĩnh dưới đất khi nổ máy
    } else {
        totalThr = constrain(rcData.throttle, PM_MOTOR_MIN_PWM, PM_MOTOR_MAX_PWM);
    }

    // Đưa góc tay cầm trực tiếp vào bộ điều khiển PID
    fc.update(rcData.roll, rcData.pitch, rcData.yaw, 
              roll_est, pitch_est, currentYaw,
              gyroX, gyroY, gyroZ, dt, totalThr, !onGroundIdle, onGroundIdle);
}

void ModeStabilize::exitMode() {
    // Dọn dẹp trạng thái khi thoát chế độ Stabilize
}
