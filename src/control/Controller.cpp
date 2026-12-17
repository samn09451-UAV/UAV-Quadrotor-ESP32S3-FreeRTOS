#include "Controller.h"
#include "alt_hold.h"
#include <cmath> // Thư viện toán học C++ chuẩn (để dùng std::sqrt)
#include <Preferences.h> // Để đọc/ghi NVS Flash cho thông số PID
#include "../system/ParamManager.h"

// Khai báo định nghĩa các biến toàn cục cho PID (Đồng bộ chuẩn 100% từ GCS pid_config.json)
float KP_ANGLE_ROLL  = 3.0f;
float KP_ANGLE_PITCH = 3.0f;
float KP_ANGLE_YAW   = 3.0f;

float KP_RATE_ROLL   = 1.8f;
float KI_RATE_ROLL   = 1.00f;
float KD_RATE_ROLL   = 0.015f;

float KP_RATE_PITCH  = 1.8f;
float KI_RATE_PITCH  = 1.00f;
float KD_RATE_PITCH  = 0.015f;

float KP_RATE_YAW    = 1.8f;
float KI_RATE_YAW    = 1.00f;
float KD_RATE_YAW    = 0.05f;

float PID_ALT_P      = 150.0f;
float PID_ALT_I      = 4.0f;
float PID_ALT_D      = 1.0f;
float PID_ALT_POS_P  = 1.0f;

float PID_POS_P              = 1.0f;
float MAX_ACCEL_XY           = 2.0f;   // Gia tốc ngang tối đa (m/s²)
float MAX_VEL_XY             = 2.0f;   // Vận tốc ngang tối đa (m/s)
float PID_VEL_XY_P           = 0.30f;  // Khâu P vận tốc
float PID_VEL_XY_I           = 0.15f;  // Khâu I — chống gió (nâng từ 0.05f lên 0.15f)
float PID_VEL_XY_D           = 0.005f; // Khâu D — hãm rung giật
float PID_VEL_XY_I_MAX       = 2.0f;   // Giới hạn tích lũy I (Anti-windup)
float MAX_VEL_XY_STICK       = 6.0f;   // Vận tốc tối đa khi đẩy hết cần (m/s)
float MAX_LEAN_ANGLE_POSHOLD = 20.0f;  // Góc nghiêng tối đa an toàn tổng trong PosHold (độ)

float GYRO_CUTOFF_FREQ  = 80.0f;
float ACCEL_CUTOFF_FREQ = 55.0f;
float DTERM_CUTOFF_FREQ = 5.4f;

FlightController::FlightController() {
    resetPID();
    // Lưu ý: Không gọi loadPID() trong Constructor toàn cục trước khi setup() khởi tạo NVS.
    // setup() sẽ gọi loadPID() chính thức sau khi phần cứng và NVS đã sẵn sàng.
}

void FlightController::resetPID() {
    // Xóa sạch lưu trữ của khâu I, bộ lọc D-Term và dữ liệu Gyro cũ khi ngắt động cơ.
    I_term_Roll = 0.0f; pre_gyroX = 0.0f;
    I_term_Pitch = 0.0f; pre_gyroY = 0.0f;
    I_term_Yaw = 0.0f; pre_gyroZ = 0.0f;
    targetYaw = 0.0f;
    dtermRollFilter.reset();
    dtermPitchFilter.reset();
    
    motor1 = 0.0f; motor2 = 0.0f; motor3 = 0.0f; motor4 = 0.0f;
}

// Hàm bọc góc an toàn trong khoảng [-180.0, +180.0) — Xử lý triệt để điểm kỳ dị 180 độ
static inline float wrap180Deg(float angle) {
    while (angle >= 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

// Đồng bộ góc khóa mũi và xả sạch I-term Yaw khi chuyển chế độ bay (Bumpless Transfer)
void FlightController::syncYawTarget(float currentYawDeg, bool resetYawI) {
    targetYaw = wrap180Deg(currentYawDeg);
    if (resetYawI) {
        I_term_Yaw = 0.0f;
    }
}

// =======================================================
// HÀM TẠO QUỸ ĐẠO ĐỘNG HỌC (SQUARE ROOT CONTROLLER)
// =======================================================
float FlightController::sqrtController(float error, float kp, float accel_max) {
    // Tránh lỗi chia cho 0 nếu thông số chưa được cấu hình
    if (kp <= 0.0f || accel_max <= 0.0f) return 0.0f;

    // Tính điểm ngưỡng để chuyển giao giữa Phanh (Căn bậc 2) và P (Tuyến tính)
    float error_th = accel_max / (kp * kp);

    // Xử lý sai số lớn dương
    if (error > error_th) {
        return std::sqrt(2.0f * accel_max * (error - (error_th / 2.0f)));
    } 
    // Xử lý sai số lớn âm
    else if (error < -error_th) {
        return -std::sqrt(2.0f * accel_max * (-error - (error_th / 2.0f)));
    } 
    // Xử lý sai số nhỏ (trong vùng an toàn)
    else {
        return kp * error;
    }
}

// =======================================================
// THUẬT TOÁN ANGLE BOOST (BÙ GA THEO GÓC NGHIÊNG CỦA ARDUPILOT)
// =======================================================
float FlightController::calculateAngleBoost(float baseThrottle, float currentRoll, float currentPitch) {
    if (baseThrottle <= 1080.0f) {
        return baseThrottle;
    }

    float rollRad = currentRoll * (PI / 180.0f);
    float pitchRad = currentPitch * (PI / 180.0f);
    
    float ti_le_luc_nang = cos(rollRad) * cos(pitchRad);
    
    if (ti_le_luc_nang < 0.5f) {
        ti_le_luc_nang = 0.5f;
    }
    
    float he_so_bu_ga = (1.0f / ti_le_luc_nang) - 1.0f;
    float hover_thr = altHold.getHoverThrottle();
    
    return baseThrottle + (hover_thr - 1000.0f) * he_so_bu_ga;
}

// =======================================================
// HÀM CẬP NHẬT CHÍNH (Lõi xử lý của Flight Controller)
// =======================================================
void FlightController::update(float targetRoll, float targetPitch, float targetYawRate,
                              float currentRoll, float currentPitch, float currentYaw,
                              float gyroX, float gyroY, float gyroZ,
                              float dt, float baseThrottle, bool applyAngleBoost,
                              bool isGroundIdle) {

    // Khóa cứng tích phân I-term & đồng bộ đạo hàm/góc mũi khi còn nổ máy chờ dưới mặt đất (chống lật lúc cất/hạ cánh)
    if (isGroundIdle) {
        I_term_Roll  = 0.0f; pre_gyroX = gyroX;
        I_term_Pitch = 0.0f; pre_gyroY = gyroY;
        I_term_Yaw   = 0.0f; pre_gyroZ = gyroZ;
        targetYaw    = wrap180Deg(currentYaw);
        float idlePwm = constrain(baseThrottle, (float)MIN_THROTTLE, PM_MOTOR_MIN_PWM);
        motor1 = motor2 = motor3 = motor4 = idlePwm;
        return;
    }

    float compensatedThrottle = applyAngleBoost 
        ? calculateAngleBoost(baseThrottle, currentRoll, currentPitch) 
        : baseThrottle;

    // -------------------------------------------------------
    // KHỐI 1: VÒNG NGOÀI (ANGLE CONTROLLER)
    // Nhiệm vụ: Đổi Yêu cầu Vị trí (Góc) -> Yêu cầu Vận tốc (Tốc độ xoay)
    // -------------------------------------------------------
    float errorAngleRoll = targetRoll - currentRoll;
    float errorAnglePitch = targetPitch - currentPitch;

    // Gia tốc góc tối đa (Độ/s^2). Giới hạn vật lý sức mạnh của motor.
    const float MAX_ACCEL = 300.0f;   

    // Xuất ra Tốc độ xoay mục tiêu cực mượt mà
    float targetRateRoll = sqrtController(errorAngleRoll, KP_ANGLE_ROLL, MAX_ACCEL);
    float targetRatePitch = sqrtController(errorAnglePitch, KP_ANGLE_PITCH, MAX_ACCEL);
    
    // 1. RC DEADBAND CHO YAW & BỌC GÓC CHUẨN
    currentYaw = wrap180Deg(currentYaw);
    targetYaw  = wrap180Deg(targetYaw);

    float cleanYawRateInput = (fabsf(targetYawRate) < 2.0f) ? 0.0f : targetYawRate;
    float targetRateYaw = 0.0f;

    // 2. KHỐI 1B: PHÂN TÁCH LOGIC ĐIỀU KHIỂN YAW (ArduPilot Style)
    if (fabsf(cleanYawRateInput) > 0.0f) {
        // TRẠNG THÁI ĐANG XOAY CHỦ ĐỘNG: Xuất thẳng tốc độ xoay và bám targetYaw theo mũi.
        // Giữ nguyên I_term_Yaw hiện có để không mất lực chống gió ngang khi xoay mũi nhẹ / AutoMission!
        targetRateYaw = cleanYawRateInput;
        targetYaw     = currentYaw;
    } else {
        // TRẠNG THÁI KHÓA HƯỚNG CỐ ĐỊNH (HEADING HOLD):
        // Dưới đất: liên tục đồng bộ góc
        if (baseThrottle < 1080.0f) {
            targetYaw = currentYaw;
        }

        float errorAngleYaw = wrap180Deg(targetYaw - currentYaw);

        // Kẹp sai số góc tối đa ±45 độ để drone không bao giờ giật xoay 200 deg/s
        errorAngleYaw = constrain(errorAngleYaw, -45.0f, 45.0f);

        targetRateYaw = constrain(KP_ANGLE_YAW * errorAngleYaw, -200.0f, 200.0f);
    }

    // -------------------------------------------------------
    // KHỐI 2: VÒNG TRONG (RATE CONTROLLER) & XỬ LÝ TRỤC YAW
    // -------------------------------------------------------
    float ErrorRoll = targetRateRoll - gyroX;
    float ErrorPitch = targetRatePitch - gyroY;
    float ErrorYaw = targetRateYaw - gyroZ; // Đổi sang dấu (-) chuẩn ArduPilot (do gyroZ đã đồng bộ dương quay Phải)
    // -------------------------------------------------------
    // KHỐI 3: KHÓA KHÂU TÍCH PHÂN (I-TERM GROUND LOCK & INTEGRATION)
    // Chống tích lũy khâu I (I-term windup) khi drone đang ở dưới đất (ga thấp)
    // -------------------------------------------------------
    if (baseThrottle < 1080.0f) {
        I_term_Roll = 0.0f;
        I_term_Pitch = 0.0f;
        I_term_Yaw = 0.0f;
        targetYaw = currentYaw; // Lock targetYaw to currentYaw on the ground!
    } else {
        // Chỉ cho phép cộng dồn sai số I khi đã kéo ga cất cánh
        I_term_Roll += KI_RATE_ROLL * ErrorRoll * dt; 
        if (I_term_Roll > IMAX_ROLL) I_term_Roll = IMAX_ROLL;        
        else if (I_term_Roll < -IMAX_ROLL) I_term_Roll = -IMAX_ROLL; 

        I_term_Pitch += KI_RATE_PITCH * ErrorPitch * dt;
        if (I_term_Pitch > IMAX_PITCH) I_term_Pitch = IMAX_PITCH;
        else if (I_term_Pitch < -IMAX_PITCH) I_term_Pitch = -IMAX_PITCH;

        // Trục Yaw: chỉ đóng băng tích lũy I khi phi công vặn cần Yaw gắt (> 60 deg/s);
        // giữ và tích lũy bình thường khi quay nhẹ / AutoMission xoay mũi chống gió ngang
        if (fabsf(cleanYawRateInput) <= 60.0f) {
            I_term_Yaw += KI_RATE_YAW * ErrorYaw * dt;
            if (I_term_Yaw > IMAX_YAW) I_term_Yaw = IMAX_YAW;
            else if (I_term_Yaw < -IMAX_YAW) I_term_Yaw = -IMAX_YAW;
        }
    }

    // -------------------------------------------------------
    // KHỐI 4: TÍNH TOÁN ĐẦU RA PID
    // -------------------------------------------------------
    // --- TRỤC ROLL (PID) ---
    float P_Roll = KP_RATE_ROLL * ErrorRoll; // Phản ứng tức thời
    float gyro_delta_X = gyroX - pre_gyroX; // Tính độ chênh lệch vận tốc xoay
    
    // Áp dụng bộ lọc PT1 cho khâu D-Term (tránh khuếch đại nhiễu tần số cao)
    dtermRollFilter.setCutoffFrequency(DTERM_CUTOFF_FREQ, dt);
    float raw_D_Roll = -KD_RATE_ROLL * (gyro_delta_X / dt);
    float D_Roll = dtermRollFilter.update(raw_D_Roll);
    
    float Out_Roll = P_Roll + I_term_Roll + D_Roll; // Chốt lệnh chênh lệch công suất
    pre_gyroX = gyroX; // Lưu dữ liệu cho chu kỳ tiếp theo

    // --- TRỤC PITCH (PID) ---
    float P_Pitch = KP_RATE_PITCH * ErrorPitch;
    float gyro_delta_Y = gyroY - pre_gyroY;
    
    // Áp dụng bộ lọc PT1 cho khâu D-Term (tránh khuếch đại nhiễu tần số cao)
    dtermPitchFilter.setCutoffFrequency(DTERM_CUTOFF_FREQ, dt);
    float raw_D_Pitch = -KD_RATE_PITCH * (gyro_delta_Y / dt);
    float D_Pitch = dtermPitchFilter.update(raw_D_Pitch);
    
    float Out_Pitch = P_Pitch + I_term_Pitch + D_Pitch;
    pre_gyroY = gyroY;

    // --- TRỤC YAW (PI - Không sử dụng khâu D) ---
    float P_Yaw = KP_RATE_YAW * ErrorYaw;
    float Out_Yaw = P_Yaw + I_term_Yaw;
    pre_gyroZ = gyroZ; // Đồng bộ dữ liệu cũ

    // -------------------------------------------------------
    // KHỐI 5: BỘ TRỘN ĐỘNG CƠ (MIXER - QUAD X)
    // Nhiệm vụ: Phân bổ lệnh tổng hợp (Ga gốc + Chênh lệch P/I/D) ra 4 cánh quạt
    // -------------------------------------------------------
    // Motor 1 (Trước Phải - CCW): GIẢM Roll (-), GIẢM Pitch (-), TĂNG Yaw (+)
    motor1 = compensatedThrottle - Out_Roll - Out_Pitch + Out_Yaw; 
    
    // Motor 2 (Sau Trái - CCW): TĂNG Roll (+), TĂNG Pitch (+), TĂNG Yaw (+)
    motor2 = compensatedThrottle + Out_Roll + Out_Pitch + Out_Yaw; 
    
    // Motor 3 (Trước Trái - CW): TĂNG Roll (+), GIẢM Pitch (-), GIẢM Yaw (-)
    motor3 = compensatedThrottle + Out_Roll - Out_Pitch - Out_Yaw; 
    
    // Motor 4 (Sau Phải - CW): GIẢM Roll (-), TĂNG Pitch (+), GIẢM Yaw (-)
    motor4 = compensatedThrottle - Out_Roll + Out_Pitch - Out_Yaw;
    
    // Khóa biên độ an toàn (Clamp): Cắt ngọn nếu lệnh vượt quá khả năng của ESC
    if (motor1 > PM_MAX_THROTTLE) motor1 = PM_MAX_THROTTLE;
    if (motor2 > PM_MAX_THROTTLE) motor2 = PM_MAX_THROTTLE;
    if (motor3 > PM_MAX_THROTTLE) motor3 = PM_MAX_THROTTLE;
    if (motor4 > PM_MAX_THROTTLE) motor4 = PM_MAX_THROTTLE;

    // Đảm bảo motor không bao giờ dừng hẳn trên không (Tránh mất đồng bộ ESC)
    // PM_MOTOR_MIN_PWM: Ngưỡng an toàn tối thiểu khi đang bay (cho phép chỉnh qua GCS)
    if (motor1 < PM_MOTOR_MIN_PWM) motor1 = PM_MOTOR_MIN_PWM;
    if (motor2 < PM_MOTOR_MIN_PWM) motor2 = PM_MOTOR_MIN_PWM;
    if (motor3 < PM_MOTOR_MIN_PWM) motor3 = PM_MOTOR_MIN_PWM;
    if (motor4 < PM_MOTOR_MIN_PWM) motor4 = PM_MOTOR_MIN_PWM;
}

// =======================================================
// HÀM TỰ ĐỘNG LOAD/SAVE PID TỪ FLASH NVS
// =======================================================

void loadPID() {
    Preferences prefs;
    prefs.begin("pid_tuning", true); // Mở phân vùng với quyền chỉ đọc
    
    // Nạp khâu Roll/Pitch/Yaw Angle (Fallback mặc định từ GCS pid_config.json)
    KP_ANGLE_ROLL   = prefs.getFloat("kp_ang_r", 3.0f);
    KP_ANGLE_PITCH  = prefs.getFloat("kp_ang_p", 3.0f);
    KP_ANGLE_YAW    = prefs.getFloat("kp_ang_y", 3.0f);
    
    // Nạp khâu Rate (Roll, Pitch, Yaw)
    KP_RATE_ROLL    = prefs.getFloat("kp_rate_r", 1.8f);
    KI_RATE_ROLL    = prefs.getFloat("ki_rate_r", 1.00f);
    KD_RATE_ROLL    = prefs.getFloat("kd_rate_r", 0.015f);
    
    KP_RATE_PITCH   = prefs.getFloat("kp_rate_p", 1.8f);
    KI_RATE_PITCH   = prefs.getFloat("ki_rate_p", 1.00f);
    KD_RATE_PITCH   = prefs.getFloat("kd_rate_p", 0.015f);
    
    KP_RATE_YAW     = prefs.getFloat("kp_rate_y", 1.8f);
    KI_RATE_YAW     = prefs.getFloat("ki_rate_y", 1.00f);
    KD_RATE_YAW     = prefs.getFloat("kd_rate_y", 0.05f);

    // Nạp khâu giữ độ cao Z-PID
    PID_ALT_P       = prefs.getFloat("pid_alt_p", 150.0f);
    PID_ALT_I       = prefs.getFloat("pid_alt_i", 4.0f);
    PID_ALT_D       = prefs.getFloat("pid_alt_d", 1.0f);
    PID_ALT_POS_P   = prefs.getFloat("pid_alt_pos_p", 1.0f);

    // Nạp khâu PosHold PID 2D & Cấu hình vị trí
    PID_POS_P               = prefs.getFloat("pos_p", 1.0f);
    PID_VEL_XY_P            = prefs.getFloat("pos_vel_p", 0.30f);
    PID_VEL_XY_I            = prefs.getFloat("pos_vel_i", 0.15f);
    PID_VEL_XY_D            = prefs.getFloat("pos_vel_d", 0.005f);
    MAX_ACCEL_XY            = prefs.getFloat("max_acc_xy", 2.0f);
    MAX_VEL_XY              = prefs.getFloat("max_vel_xy", 2.0f);
    MAX_VEL_XY_STICK        = prefs.getFloat("max_vel_stk", 6.0f);
    MAX_LEAN_ANGLE_POSHOLD  = prefs.getFloat("max_lean_pos", 20.0f);
    
    // Nạp tần số cắt bộ lọc phần mềm
    GYRO_CUTOFF_FREQ  = prefs.getFloat("gyro_lpf", 80.0f);
    ACCEL_CUTOFF_FREQ = prefs.getFloat("accel_lpf", 55.0f);
    DTERM_CUTOFF_FREQ = prefs.getFloat("dterm_lpf", 5.4f);
    
    // Nạp ga lơ lửng đã học từ Flash NVS
    float loaded_hover = prefs.getFloat("hover_thr", HOVER_THROTTLE);
    altHold.setHoverThrottle(loaded_hover);
    PM_HOVER_THROTTLE = loaded_hover; // Đồng bộ RAM ParamManager để GCS đọc được đúng giá trị thực tế
    
    prefs.end();
}

void savePID() {
    Preferences prefs;
    prefs.begin("pid_tuning", false); // Mở phân vùng với quyền đọc/ghi
    
    // Ghi khâu Roll/Pitch/Yaw Angle
    prefs.putFloat("kp_ang_r", KP_ANGLE_ROLL);
    prefs.putFloat("kp_ang_p", KP_ANGLE_PITCH);
    prefs.putFloat("kp_ang_y", KP_ANGLE_YAW);
    
    // Ghi khâu Rate (Roll, Pitch, Yaw)
    prefs.putFloat("kp_rate_r", KP_RATE_ROLL);
    prefs.putFloat("ki_rate_r", KI_RATE_ROLL);
    prefs.putFloat("kd_rate_r", KD_RATE_ROLL);
    
    prefs.putFloat("kp_rate_p", KP_RATE_PITCH);
    prefs.putFloat("ki_rate_p", KI_RATE_PITCH);
    prefs.putFloat("kd_rate_p", KD_RATE_PITCH);
    
    prefs.putFloat("kp_rate_y", KP_RATE_YAW);
    prefs.putFloat("ki_rate_y", KI_RATE_YAW);
    prefs.putFloat("kd_rate_y", KD_RATE_YAW);

    // Ghi khâu giữ độ cao Z-PID
    prefs.putFloat("pid_alt_p", PID_ALT_P);
    prefs.putFloat("pid_alt_i", PID_ALT_I);
    prefs.putFloat("pid_alt_d", PID_ALT_D);
    prefs.putFloat("pid_alt_pos_p", PID_ALT_POS_P);

    // Ghi khâu PosHold PID 2D & Cấu hình vị trí
    prefs.putFloat("pos_p", PID_POS_P);
    prefs.putFloat("pos_vel_p", PID_VEL_XY_P);
    prefs.putFloat("pos_vel_i", PID_VEL_XY_I);
    prefs.putFloat("pos_vel_d", PID_VEL_XY_D);
    prefs.putFloat("max_acc_xy", MAX_ACCEL_XY);
    prefs.putFloat("max_vel_xy", MAX_VEL_XY);
    prefs.putFloat("max_vel_stk", MAX_VEL_XY_STICK);
    prefs.putFloat("max_lean_pos", MAX_LEAN_ANGLE_POSHOLD);
    
    // Ghi các tần số cắt của bộ lọc phần mềm
    prefs.putFloat("gyro_lpf", GYRO_CUTOFF_FREQ);
    prefs.putFloat("accel_lpf", ACCEL_CUTOFF_FREQ);
    prefs.putFloat("dterm_lpf", DTERM_CUTOFF_FREQ);
    
    // Ghi ga lơ lửng đã học vào Flash NVS
    float learned_hover = altHold.getHoverThrottle();
    prefs.putFloat("hover_thr", learned_hover);
    PM_HOVER_THROTTLE = learned_hover; // Đồng bộ sang ParamManager
    
    prefs.end();
}