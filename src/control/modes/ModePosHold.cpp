#include "ModePosHold.h"
#include "../../config/Config.h"
#include "../../system/SensorManager.h"
#include "../../system/FlightTasks.h"     // Chứa kalman2D_PosX và kalman2D_PosY
#include "../../drivers/EspNowManager.h"
#include "../../system/ParamManager.h"

ModePosHold modePosHold;

extern SensorManager sensorManager;
extern float currentYaw;
extern volatile bool isSystemArmed;

// =============================================================================
// setupMode(): Được gọi 1 lần khi chuyển sang PosHold (và lặp ở 500Hz khi DISARM)
// =============================================================================
void ModePosHold::setupMode() {
    // Kiểm tra chế độ trước đó (state.flightMode được cập nhật sau khi setupMode kết thúc)
    const bool comingFromAltCtrl = isSystemArmed && (
        state.flightMode == ALTITUDE_HOLD_MODE ||
        state.flightMode == POSITION_HOLD_MODE ||
        state.flightMode == AUTO_MISSION_MODE
    );
    const bool comingFromPosCtrl = isSystemArmed && (
        state.flightMode == POSITION_HOLD_MODE ||
        state.flightMode == AUTO_MISSION_MODE
    );

    is_gps_quality_acceptable       = false;
    is_position_control_active      = false;
    is_gps_currently_good           = false;

    last_gps_poll_timestamp_ms      = 0;
    gps_became_good_timestamp_ms    = 0;
    gps_became_bad_timestamp_ms     = 0;

    is_altitude_locked              = false;
    target_altitude_m               = 0.0f;
    has_takeoff_triggered           = false;
    throttle_entry_center_pwm       = 1500.0f;
    is_throttle_remapped            = false;

    // 1. Giữ nguyên I-term độ cao khi chuyển từ ALT_HOLD / AUTO trên không (hết vọt +0.42m!)
    if (!comingFromAltCtrl) {
        altHold.resetController();
    }

    // 2. Giữ nguyên I-term bù gió ngang khi thoát từ AUTO về POS_HOLD trên không
    if (comingFromPosCtrl) {
        posHold.guard.reset();
        posHold.unlockPosition();
    } else {
        posHold.reset();
    }

    // 3. Nếu chuyển sang chế độ PosHold khi đang bay trên không
    const float curAlt = altHold.getEstimatedAltitude();
    if (isSystemArmed && (rc.getThrottle() > 1150.0f || curAlt >= 0.35f)) {
        const float vz            = altHold.getEstimatedVelocity();
        const float stop_dist     = constrain((vz * fabsf(vz)) / (2.0f * 1.5f), -1.0f, 1.0f);
        has_takeoff_triggered     = true;
        is_altitude_locked        = true;
        target_altitude_m         = fmaxf(0.15f, curAlt + stop_dist);
        throttle_entry_center_pwm = rc.getThrottle();
        is_throttle_remapped      = true;

        // Chỉ chốt MỎ NEO ngay khi ĐÃ CÓ Home + GPS đạt 3D-Fix tươi + Kalman khỏe
        SystemData sys;
        const uint32_t nowMs = millis();
        const bool gpsOkNow  = sensorManager.readAllData(sys) &&
                               posHold.isHomeSet() &&
                               checkGpsQuality(sys.gpsNumSV, sys.gpsFixMode, sys.gpsDOP) &&
                               ((nowMs - sys.gpsTimestamp) < POSHOLD_GPS_MAX_DATA_AGE_MS);

        if (gpsOkNow && kalman2D_PosX.isHealthy() && kalman2D_PosY.isHealthy()) {
            float curN = kalman2D_PosX.getPosition();
            float curE = kalman2D_PosY.getPosition();

            // Khóa CHÍNH XÁC tại tọa độ mét hiện tại — điểm neo này SẼ KHÔNG thay đổi
            posHold.lockAtCoordinates(curN, curE);

            is_position_control_active   = true;
            is_gps_quality_acceptable    = true;
            is_gps_currently_good        = true;
            gps_became_good_timestamp_ms = nowMs;
            DEBUG_PRINTF("[PosHold] Mo neo co dinh tai: N=%.2fm, E=%.2fm\n", curN, curE);
        }
    }
}

// ----------------------------------------------------------------------------
// KIỂM TRA CHẤT LƯỢNG TÍN HIỆU GPS CÓ ĐẠT TIÊU CHUẨN AN TOÀN HAY KHÔNG
// ----------------------------------------------------------------------------
bool ModePosHold::checkGpsQuality(uint8_t numSV, uint8_t fixType, float hdop) {
    return (numSV >= POSHOLD_MIN_SATS) &&
           (fixType >= POSHOLD_MIN_FIX) &&
           (hdop > 0.01f && hdop < POSHOLD_MAX_HDOP);
}

// ----------------------------------------------------------------------------
// GIÁM SÁT TÍN HIỆU GPS CÓ BỘ ĐỆM THỜI GIAN (HYSTERESIS) CHẠY Ở TẦN SỐ 20Hz
// ----------------------------------------------------------------------------
void ModePosHold::superviseGpsSignal() {
    const uint32_t nowMs = millis();

    // Giảm tần số đọc xuống 20Hz (mỗi 50ms) để tiết kiệm CPU cho vòng lặp 500Hz
    if (nowMs - last_gps_poll_timestamp_ms < POSHOLD_GPS_POLL_INTERVAL_MS) {
        return;
    }
    last_gps_poll_timestamp_ms = nowMs;

    SystemData sys;
    bool isGpsValidNow = false;

    if (sensorManager.readAllData(sys)) {
        // Tiêu chuẩn: Đã có điểm Home + Thông số GPS tốt + Bản tin không bị quá cũ (> 1.5s)
        isGpsValidNow = posHold.isHomeSet() &&
                        checkGpsQuality(sys.gpsNumSV, sys.gpsFixMode, sys.gpsDOP) &&
                        ((nowMs - sys.gpsTimestamp) < POSHOLD_GPS_MAX_DATA_AGE_MS);
    }

    if (isGpsValidNow) {
        if (!is_gps_currently_good) {
            is_gps_currently_good        = true;
            gps_became_good_timestamp_ms = nowMs; // Bắt đầu tính giờ GPS tốt
        }
        gps_became_bad_timestamp_ms = 0;
    } else {
        if (is_gps_currently_good || gps_became_bad_timestamp_ms == 0) {
            is_gps_currently_good       = false;
            gps_became_bad_timestamp_ms = nowMs;  // Bắt đầu tính giờ GPS bị xấu
        }
        gps_became_good_timestamp_ms = 0;
    }
}

// ----------------------------------------------------------------------------
// QUYẾT ĐỊNH BẬT / TẮT QUYỀN ĐIỀU KHIỂN CỦA POSHOLD
// ----------------------------------------------------------------------------
void ModePosHold::supervisePositionEngage() {
    const uint32_t nowMs = millis();

    // 1. Kiểm tra sức khỏe của bộ lọc Kalman 2D (chống NaN, Inf và phân kỳ)
    const bool isKalmanHealthy = kalman2D_PosX.isHealthy() && kalman2D_PosY.isHealthy();

    if (!is_position_control_active) {
        // ĐIỀU KIỆN KÍCH HOẠT: GPS tốt + Kalman lành lặn -> Kích hoạt giữ vị trí ngay lập tức
        const bool isGpsStableEnough = is_gps_currently_good && 
                                       ((nowMs - gps_became_good_timestamp_ms) >= POSHOLD_GPS_STABLE_REQUIRED_MS);

        if (isGpsStableEnough && isKalmanHealthy) {
            is_position_control_active = true;
            is_gps_quality_acceptable  = true;

            // ★ JOOP BROKKING: Chốt mỏ neo cố định tại vị trí hiện tại
            float curN = kalman2D_PosX.getPosition();
            float curE = kalman2D_PosY.getPosition();
            posHold.lockAtCoordinates(curN, curE);

            espNetwork.sendGCSMessage(0, "PosHold: Mo neo co dinh, giu vi tri");
        }
    } else {
        // ĐIỀU KIỆN NHẢ QUYỀN (FAILSAFE): GPS mất liên tục >= 500ms HOẶC bộ lọc Kalman bị lỗi
        const bool isGpsLostTimeout = !is_gps_currently_good && 
                                      (gps_became_bad_timestamp_ms != 0) &&
                                      ((nowMs - gps_became_bad_timestamp_ms) >= POSHOLD_GPS_LOST_TIMEOUT_MS);

        if (isGpsLostTimeout || !isKalmanHealthy) {
            is_position_control_active = false;
            is_gps_quality_acceptable  = false;
            espNetwork.sendGCSMessage(1, "PosHold CANH BAO: Mat GPS/Kalman, PHI CONG LAI TAY!");
        }
    }
}

// =============================================================================
// VÒNG LẶP THỰC THI CHÍNH 500Hz
// =============================================================================
void ModePosHold::run(const RCData& rcData, float roll_est, float pitch_est,
                      float gyroX, float gyroY, float gyroZ, float dt) 
{
    // -------------------------------------------------------------------------
    // 1. BẢO VỆ CHỐNG TÍCH LŨY TÍCH PHÂN KHI CHƯA RỜI MẶT ĐẤT
    // -------------------------------------------------------------------------
    if (!has_takeoff_triggered) {
        if (rcData.throttle > 1555.0f) {
            has_takeoff_triggered = true; // Phi công đẩy ga thoát hẳn vùng chết 1500+50us: Đã cất cánh
        } else {
            altHold.resetController();
            posHold.core.reset();
            posHold.guard.reset();
            posHold.unlockPosition();
            is_position_control_active = false;
            // Khóa cứng I-term dưới đất với mức ga Idle 1060us trước khi cất cánh
            fc.update(rcData.roll, rcData.pitch, rcData.yaw,
                      roll_est, pitch_est, currentYaw,
                      gyroX, gyroY, gyroZ, dt, 1060.0f, false, true);
            return;
        }
    }

    // -------------------------------------------------------------------------
    // 2. VÒNG ĐIỀU KHIỂN GIỮ ĐỘ CAO Z (ALTHOLD)
    // -------------------------------------------------------------------------
    float currentAltitude_m   = altHold.getEstimatedAltitude();
    float targetClimbRate_mps = 0.0f;

    // Hủy bỏ remap cần ga khi phi công đưa cần ga về lại giữa
    if (is_throttle_remapped && rcData.throttle >= 1470.0f && rcData.throttle <= 1530.0f) {
        is_throttle_remapped = false;
    }

    const float effectiveThrottleCenter = is_throttle_remapped ? throttle_entry_center_pwm : 1500.0f;
    const float throttleDeadzone        = 50.0f; // Vùng chết cần ga ±50us
    const float maxDeceleration         = 1.5f;
    const float throttleDiff            = rcData.throttle - effectiveThrottleCenter;

    if (fabsf(throttleDiff) < throttleDeadzone) {
        // Cần ga ở giữa: Khóa độ cao có bù quãng phanh v|v|/(2a) chống vọt lố khi thả ga
        if (!is_altitude_locked) {
            float vz          = altHold.getEstimatedVelocity();
            float stopDist    = constrain((vz * fabsf(vz)) / (2.0f * maxDeceleration), -1.0f, 1.0f);
            target_altitude_m = fmaxf(0.15f, currentAltitude_m + stopDist);
            is_altitude_locked = true;
        }
        float altitudeError_m = target_altitude_m - currentAltitude_m;
        targetClimbRate_mps   = altHold.sqrtController(altitudeError_m, PID_ALT_POS_P, maxDeceleration);
    } else {
        // Phi công gạt cần ga: Trừ 50us deadband để vận tốc leo/hạ liên tục từ 0.00 m/s
        is_altitude_locked = false;
        float excess    = (throttleDiff > 0.0f) ? (throttleDiff - throttleDeadzone) : (throttleDiff + throttleDeadzone);
        float maxTravel = (throttleDiff > 0.0f)
            ? fmaxf(50.0f, 2000.0f - effectiveThrottleCenter - throttleDeadzone)
            : fmaxf(50.0f, effectiveThrottleCenter - 1000.0f - throttleDeadzone);
        targetClimbRate_mps = PM_MAX_VERT_SPEED * constrain(excess / maxTravel, -1.0f, 1.0f);
    }

    targetClimbRate_mps = constrain(targetClimbRate_mps, -PM_MAX_VERT_SPEED, PM_MAX_VERT_SPEED);
    float baseThrottle  = altHold.updateZController(targetClimbRate_mps, dt, roll_est, pitch_est);

    // -------------------------------------------------------------------------
    // 3. VÒNG ĐIỀU KHIỂN GIỮ VỊ TRÍ MẶT PHẲNG NGANG XY — LOGIC JOOP BROKKING
    // -------------------------------------------------------------------------
    // Cập nhật trạng thái an toàn GPS & chỉ khóa mỏ neo khi đã rời mặt đất >= 0.25m (chống nghiêng trên cỏ)
    superviseGpsSignal();
    if (is_position_control_active || currentAltitude_m >= 0.25f) {
        supervisePositionEngage();
    }

    // XỬ LÝ BƯỚC NHẢY TỌA ĐỘ: Tiêu thụ bước nhảy Kalman để xóa buffer
    float deltaNorth_m = 0.0f;
    float deltaEast_m  = 0.0f;
    kalman2D_PosX.consumeJump(deltaNorth_m);
    kalman2D_PosY.consumeJump(deltaEast_m);

    // Góc lái cuối cùng gửi xuống Controller
    float finalRoll_deg  = rcData.roll;   // Mặc định: Lấy góc từ tay lái phi công
    float finalPitch_deg = rcData.pitch;

    if (is_position_control_active) {
        // Bộ điều khiển GPS tính góc sửa sai (đóng băng I-term khi phi công đang lái đè tay > 2 độ)
        float gpsRoll_deg  = 0.0f;
        float gpsPitch_deg = 0.0f;
        const bool pilotIsSteering = (fabsf(rcData.roll) > 2.0f || fabsf(rcData.pitch) > 2.0f);

        posHold.update(kalman2D_PosX.getPosition(), kalman2D_PosY.getPosition(),
                       kalman2D_PosX.getVelocity(), kalman2D_PosY.getVelocity(),
                       currentYaw, dt,
                       gpsRoll_deg, gpsPitch_deg,
                       true, pilotIsSteering); // Kalman khỏe

        // ★★★ PHÉP TRỘN GÓC JOOP BROKKING ★★★
        // Cộng trực tiếp góc cần lái phi công + góc sửa sai GPS.
        // - gpsRoll_deg chỉ kéo tối đa ±MAX_GPS_LEAN_ANGLE (±10.0°)
        // - finalRoll_deg cho phép nghiêng tới ±MAX_LEAN_ANGLE_POSHOLD (±20.0°) giúp phi công luôn làm chủ góc lái
        // - Phi công gạt cần sang phải, GPS kéo sang trái → Drone vẫn bay phải theo lệnh phi công.
        // - Phi công buông cần về 0°, chỉ còn góc GPS → Drone tự động bay ngược về mỏ neo ban đầu!
        finalRoll_deg  = constrain(rcData.roll  + gpsRoll_deg,
                                   -MAX_LEAN_ANGLE_POSHOLD, MAX_LEAN_ANGLE_POSHOLD);
        finalPitch_deg = constrain(rcData.pitch + gpsPitch_deg,
                                   -MAX_LEAN_ANGLE_POSHOLD, MAX_LEAN_ANGLE_POSHOLD);
    } else {
        // GPS lỗi hoặc Kalman chưa hội tụ: PosHold ở trạng thái DEGRADED
        float dummyRoll, dummyPitch;
        posHold.update(0.0f, 0.0f, 0.0f, 0.0f,
                       currentYaw, dt, 
                       dummyRoll, dummyPitch, 
                       false); // Kalman không khỏe -> nhả quyền lái

        // Phi công lái góc tự do (giống AltHold), finalRoll/Pitch giữ nguyên rcData
    }

    // -------------------------------------------------------------------------
    // 4. NẠP GA CƠ SỞ VÀ GÓC NGHIÊNG XUỐNG CONTROLLER TRỤC QUAY ĐỘNG CƠ
    // -------------------------------------------------------------------------
    // applyAngleBoost = false vì altHold đã tự động bù lực nâng theo góc nghiêng
    fc.update(finalRoll_deg, finalPitch_deg, rcData.yaw,
              roll_est, pitch_est, currentYaw,
              gyroX, gyroY, gyroZ, dt, 
              baseThrottle, false);
}

// ----------------------------------------------------------------------------
// THOÁT KHỎI CHẾ ĐỘ POSHOLD
// ----------------------------------------------------------------------------
void ModePosHold::exitMode() {
    is_position_control_active = false;
    posHold.unlockPosition();
}

void ModePosHold::updateDisarmedSupervision() {
    // Khi DISARM dưới đất: xóa sạch trạng thái cất cánh & mỏ neo cũ, CHỈ giám sát tín hiệu GPS
    // (KHÔNG gọi supervisePositionEngage ở đây để tránh chốt sẵn mỏ neo cũ trên mặt đất)
    has_takeoff_triggered      = false;
    is_altitude_locked         = false;
    target_altitude_m          = 0.0f;
    is_throttle_remapped       = false;
    is_position_control_active = false;
    posHold.reset();
    superviseGpsSignal();
}
