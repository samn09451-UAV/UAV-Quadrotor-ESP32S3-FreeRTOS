#include "ModeAltHold.h"
#include "../../config/Config.h"
#include "../../system/FlightTasks.h"
#include "../../system/ParamManager.h"

ModeAltHold modeAltHold;

extern volatile bool isSystemArmed;
extern float currentYaw;

// Cấu hình khi mới chuyển sang chế độ AltHold
void ModeAltHold::setupMode() {
    // Nếu đang bay ở chế độ đã dùng bộ điều khiển độ cao (AltHold / PosHold / Auto),
    // giữ nguyên I-term độ cao (Bumpless Transfer) để không bị vọt cao khi gạt công tắc
    const bool comingFromAltCtrl = isSystemArmed && (
        state.flightMode == ALTITUDE_HOLD_MODE ||
        state.flightMode == POSITION_HOLD_MODE ||
        state.flightMode == AUTO_MISSION_MODE
    );

    takeoff_triggered       = false;
    is_alt_locked           = false;
    target_altitude         = 0.0f;
    throttle_entry_center   = 1500.0f; 
    is_throttle_remapped    = false;

    if (!comingFromAltCtrl) {
        altHold.resetController();
    }

    // Tự động kích hoạt ngay lập tức nếu đang bay trên không lúc chuyển chế độ
    const float curAlt = altHold.getEstimatedAltitude();
    if (isSystemArmed && (rc.getThrottle() > 1150.0f || curAlt >= 0.35f)) {
        const float vz        = altHold.getEstimatedVelocity();
        const float stop_dist = constrain((vz * fabsf(vz)) / (2.0f * 1.5f), -1.0f, 1.0f);
        takeoff_triggered       = true;
        is_alt_locked           = true;
        target_altitude         = fmaxf(0.15f, curAlt + stop_dist);
        throttle_entry_center   = rc.getThrottle();
        is_throttle_remapped    = true;
    }
}

// Thực thi vòng lặp AltHold 500Hz
void ModeAltHold::run(const RCData& rcData, float roll_est, float pitch_est, 
                      float gyroX, float gyroY, float gyroZ, float dt) {
    float current_altitude = altHold.getEstimatedAltitude();
    float target_climb_speed = 0.0f;
    float base_throttle = 1060.0f;

    // 1. Kiểm tra cất cánh từ dưới đất (vượt hẳn mép vùng chết 1500 + 50us tránh kẹt target 0.11m)
    if (!takeoff_triggered) {
        if (rcData.throttle > 1555.0f) {
            takeoff_triggered = true;
        } else {
            altHold.resetController();
            fc.update(rcData.roll, rcData.pitch, rcData.yaw, 
                      roll_est, pitch_est, currentYaw,
                      gyroX, gyroY, gyroZ, dt, 1060.0f, false, true);
            return;
        }
    }

    // 2. Kiểm tra điều kiện trả cần tay ga về trung tâm tuyệt đối
    if (is_throttle_remapped && rcData.throttle >= 1470.0f && rcData.throttle <= 1530.0f) {
        is_throttle_remapped = false;
    }

    const float effective_center  = is_throttle_remapped ? throttle_entry_center : 1500.0f;
    const float stick_deadzone    = 50.0f; // Vùng chết ±50us giữa cần tay ga
    const float max_deceleration  = 1.5f;
    const float diff              = rcData.throttle - effective_center;

    if (fabsf(diff) < stick_deadzone) {
        // Trong vùng chết: Khóa giữ độ cao có bù quãng phanh v|v|/(2a) chống vọt lố khi thả ga
        if (!is_alt_locked) {
            float vz        = altHold.getEstimatedVelocity();
            float stop_dist = constrain((vz * fabsf(vz)) / (2.0f * max_deceleration), -1.0f, 1.0f);
            target_altitude = fmaxf(0.15f, current_altitude + stop_dist);
            is_alt_locked   = true;
        }
        float alt_error    = target_altitude - current_altitude;
        target_climb_speed = altHold.sqrtController(alt_error, PID_ALT_POS_P, max_deceleration);
    } else {
        // Ngoài vùng chết: Trừ 50us deadband để tốc độ leo/hạ liên tục từ 0.00 m/s
        is_alt_locked = false;
        float excess     = (diff > 0.0f) ? (diff - stick_deadzone) : (diff + stick_deadzone);
        float max_travel = (diff > 0.0f)
            ? fmaxf(50.0f, 2000.0f - effective_center - stick_deadzone)
            : fmaxf(50.0f, effective_center - 1000.0f - stick_deadzone);
        target_climb_speed = PM_MAX_VERT_SPEED * constrain(excess / max_travel, -1.0f, 1.0f);
    }
    
    target_climb_speed = constrain(target_climb_speed, -PM_MAX_VERT_SPEED, PM_MAX_VERT_SPEED);

    // 3. Tính toán ga cơ sở (Base Throttle + Angle Boost) từ bộ điều khiển AltHold
    base_throttle = altHold.updateZController(target_climb_speed, dt, roll_est, pitch_est);

    // 4. Kẹp biên an toàn góc nghiêng tay lái trong chế độ AltHold (tối đa ±30 độ)
    float safeRoll  = constrain(rcData.roll,  -MAX_LEAN_ANGLE_ALTHOLD, MAX_LEAN_ANGLE_ALTHOLD);
    float safePitch = constrain(rcData.pitch, -MAX_LEAN_ANGLE_ALTHOLD, MAX_LEAN_ANGLE_ALTHOLD);

    // Đẩy ga và góc mục tiêu nạp xuống bộ điều khiển góc nghiêng (applyAngleBoost = false vì altHold đã bù)
    fc.update(safeRoll, safePitch, rcData.yaw, 
              roll_est, pitch_est, currentYaw,
              gyroX, gyroY, gyroZ, dt, base_throttle, false);
}

void ModeAltHold::exitMode() {
    takeoff_triggered = false;
    is_alt_locked = false;
}

void ModeAltHold::updateDisarmedSupervision() {
    takeoff_triggered    = false;
    is_alt_locked        = false;
    target_altitude      = 0.0f;
    is_throttle_remapped = false;
}
