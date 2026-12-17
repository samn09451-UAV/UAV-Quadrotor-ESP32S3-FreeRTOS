#include "alt_hold.h"
#include "../system/ParamManager.h"

// Khởi tạo đối tượng toàn cục (Sử dụng tham số nhiễu từ Config.h)
AltHold altHold(Q_ACCEL_Z_NOISE, R_BARO_NOISE);

AltHold::AltHold(float q_accel, float r_baro) : kalmanZ(q_accel, r_baro) {
    reset();
}

void AltHold::reset() {
    resetController();
    
    accel_z_bias = 0.0f;
    baro_bias = 0.0f;
    bias_samples = 0;
    baro_samples = 0;
    bias_done = false;
    last_baro_time = 0;
    last_lidar_time = 0;
    last_armed_state = false;
    lidar_blend_ratio = 0.0f;
    prev_lidar_alt_m = 0.0f;
    lidar_jump_confirm_count = 0;
    kalmanZ.reset();
    hover_throttle = HOVER_THROTTLE; // Khởi tạo mốc ga mặc định từ Config.h khi reset
}

void AltHold::resetController() {
    climb_speed_error_sum = 0.0f;
    previous_climb_speed = kalmanZ.getVelocity(); // Đồng bộ vận tốc thực, khử sốc D-term khi vào AltHold trên không
    smooth_vertical_accel_mps2 = 0.0f;
}

void AltHold::requestRecalibrate() {
    float saved_hover = hover_throttle; // Bảo toàn mức ga lơ lửng đã học từ NVS qua các lần Calib cảm biến
    reset();
    hover_throttle = saved_hover;
    DEBUG_PRINTLN("[AltHold] Da xoa Offset cu (giu nguyen Hover Throttle). Dang lay lai mau Baro & Accel...");
}

// =============================================================================
// BƯỚC 1: ƯỚC LƯỢNG ĐỘ CAO (z) & VẬN TỐC DỌC (v) — DUNG HỢP IMU + LIDAR + BARO
// =============================================================================
// Nguyên lý hoạt động qua 6 bước tuần tự ở 500Hz:
//   (1) 1 giây đầu sau cấp nguồn: lấy trung bình tĩnh để trừ lệch (bias) ban đầu.
//   (2) Bù góc nghiêng hình học cos(roll)*cos(pitch) cho tia laser Lidar MT-06.
//   (3) Ngay khoảnh khắc ARM: chốt cứng mốc mặt đất 0.00m (tách độc lập Baro khỏi MT-06 suốt lúc bay).
//   (4) Dự báo Kalman Z ở 500Hz bằng gia tốc thẳng đứng từ IMU.
//   (5) Cổng lọc gai độ chụm 15 mẫu (chặn 100% nhiễu nắng nhảy loạn xạ ở tầng cao) & trượt mượt lidar_blend_ratio.
//   (6) Chỉ gọi kalmanZ.update() ĐÚNG khi từng cảm biến có timestamp mới (không đập lặp 500Hz).
// =============================================================================
void AltHold::updateEstimation(float raw_accelZ, float baroAlt_m, uint32_t baroTimestamp, 
                              float dt, bool isArmed, 
                              float lidarDist_m, bool isLidarValid, uint32_t lidarTimestamp,
                              float roll_deg, float pitch_deg) {
    // -------------------------------------------------------------------------
    // 1. LẤY MẪU KHỞI TẠO BAN ĐẦU KHI VỪA CẮM NGUỒN (1 GIÂY ĐẦU)
    // -------------------------------------------------------------------------
    if (!bias_done) {
        accel_z_bias += raw_accelZ;
        bias_samples++;

        if (baroTimestamp != last_baro_time) {
            baro_bias += baroAlt_m;
            baro_samples++;
            last_baro_time = baroTimestamp;
        }

        if (bias_samples >= 500) { // 500 mẫu (1 giây) đủ để chốt mốc sơ bộ ban đầu
            accel_z_bias /= (float)bias_samples;
            if (baro_samples > 0) baro_bias /= (float)baro_samples;
            bias_done = true;
            kalmanZ.reset();
        }
        return;
    }

    // -------------------------------------------------------------------------
    // 2. BÙ TRỪ GÓC NGHIÊNG HÌNH HỌC CHO TIA LASER LIDAR MT-06
    // -------------------------------------------------------------------------
    float rollRad  = roll_deg  * (PI / 180.0f);
    float pitchRad = pitch_deg * (PI / 180.0f);
    float cosTilt  = cosf(rollRad) * cosf(pitchRad);
    if (cosTilt < 0.866f) cosTilt = 0.866f; // Chặn góc nghiêng tối đa 30 độ (cos(30°) = 0.866)

    float cleanLidarAlt = lidarDist_m * cosTilt;

    // Giới hạn an toàn AltHold: chỉ hiệu chỉnh độ cao khi nghiêng <= 30 độ
    bool isTiltSafe = (fabsf(roll_deg) <= MAX_LEAN_ANGLE_ALTHOLD) && 
                      (fabsf(pitch_deg) <= MAX_LEAN_ANGLE_ALTHOLD);

    bool isLidarHealthy = isTiltSafe && isLidarValid && 
                          (cleanLidarAlt >= LIDAR_ALT_MIN) && 
                          (cleanLidarAlt <= LIDAR_ALT_MAX);

    // -------------------------------------------------------------------------
    // 3. PHÁT HIỆN KHOẢNH KHẮC GẠT CẦN ARM (DISARMED -> ARMED)
    // -------------------------------------------------------------------------
    if (!last_armed_state && isArmed) {
        if (isLidarHealthy) {
            baro_bias         = baroAlt_m - cleanLidarAlt;
            lidar_blend_ratio = (cleanLidarAlt <= LIDAR_FADE_START) ? 1.0f : 0.0f;
            prev_lidar_alt_m  = cleanLidarAlt;
        } else {
            baro_bias         = baroAlt_m;
            lidar_blend_ratio = 0.0f;
            prev_lidar_alt_m  = 0.0f;
        }
        lidar_jump_confirm_count = 0;
        kalmanZ.reset();       // Đưa độ cao ước lượng về đúng 0.00m tuyệt đối
        resetController();     // Xóa sạch khâu tích phân I-term cũ
        DEBUG_PRINTLN("[AltHold] KHOANH KHAC ARM: Da chot moc mat dat 0.00m (Lidar + Baro)!");
    }
    last_armed_state = isArmed;

    // -------------------------------------------------------------------------
    // 4. DỰ BÁO KALMAN 2D (500Hz) BẰNG GIA TỐC THẲNG ĐỨNG TỪ IMU
    // -------------------------------------------------------------------------
    float clean_accelZ = raw_accelZ - accel_z_bias;
    kalmanZ.predict(clean_accelZ, dt);

    // -------------------------------------------------------------------------
    // 5. KIỂM TRA MẪU MỚI, CỔNG CHỐNG NHIỄU NẮNG ĐỘ CHỤM & TRƯỢT TỶ TRỌNG MƯỢT
    // -------------------------------------------------------------------------
    bool hasNewBaro  = (baroTimestamp != last_baro_time);
    bool hasNewLidar = isLidarHealthy && (lidarTimestamp != last_lidar_time);

    // Cổng xác nhận bước nhảy lớn (> 0.60m) có KIỂM TRA ĐỘ CHỤM:
    // - Nếu đang bay cao vượt hẳn trần Lidar (> LIDAR_ALT_MAX + 0.50m = 5.30m): chặn hoàn toàn nhiễu nắng MT-06!
    // - Nếu lệch > 0.60m ở tầng thấp: chỉ tăng bộ đếm khi các mẫu Lidar liên tiếp CHỤM NHAU (< 0.12m/mẫu).
    //   Nhiễu nắng nhảy loạn xạ (1.5m, 3.8m, 2.1m...) sẽ tự reset bộ đếm về 0 ngay lập tức!
    bool isLidarTrusted = false;
    if (isLidarHealthy) {
        const float currentEstAlt = kalmanZ.getAltitude();
        const float lidarDiff_m   = fabsf(cleanLidarAlt - currentEstAlt);

        if (!isArmed || lidarDiff_m < 0.60f) {
            lidar_jump_confirm_count = 0;
            isLidarTrusted = true;
            if (hasNewLidar) {
                prev_lidar_alt_m = cleanLidarAlt;
            }
        } else if (currentEstAlt <= (LIDAR_ALT_MAX + 0.50f)) {
            if (hasNewLidar) {
                float stepDiff_m = fabsf(cleanLidarAlt - prev_lidar_alt_m);
                prev_lidar_alt_m = cleanLidarAlt;
                if (stepDiff_m < 0.12f) {
                    if (lidar_jump_confirm_count < 15) lidar_jump_confirm_count++;
                } else {
                    lidar_jump_confirm_count = 0; // Mẫu nhảy loạn xạ -> nhiễu nắng, hủy ngay!
                }
            }
            isLidarTrusted = (lidar_jump_confirm_count >= 15);
        } else {
            // Đang bay hành trình trên cao (> 5.30m): mọi số đọc < 4.80m của MT-06 đều là nhiễu nắng hoặc ngọn cây
            lidar_jump_confirm_count = 0;
            isLidarTrusted = false;
        }
    } else {
        lidar_jump_confirm_count = 0;
    }

    // Tính tỷ trọng Lidar mục tiêu theo độ cao:
    // - Dưới LIDAR_FADE_START (3.00m): 100% Lidar (1.0)
    // - Từ 3.00m đến LIDAR_ALT_MAX (4.80m): giảm tuyến tính từ 1.0 về 0.0 (chuyển sang Baro Normal Mode)
    float targetBlendRatio = 0.0f;
    if (isLidarTrusted) {
        if (cleanLidarAlt <= LIDAR_FADE_START) {
            targetBlendRatio = 1.0f;
        } else {
            targetBlendRatio = constrain((LIDAR_ALT_MAX - cleanLidarAlt) / (LIDAR_ALT_MAX - LIDAR_FADE_START), 0.0f, 1.0f);
        }
    }

    // Trượt mượt tỷ trọng theo thời gian (tốc độ 2.5/giây -> mất ~0.4s chuyển 0 <-> 1, triệt tiêu sóng vuông)
    float maxBlendStep = 2.5f * dt;
    lidar_blend_ratio += constrain(targetBlendRatio - lidar_blend_ratio, -maxBlendStep, maxBlendStep);

    // TÁCH ĐỘC LẬP TUYỆT ĐỐI BARO KHỎI MT-06 KHI ĐANG BAY:
    // Chỉ căn chỉnh mốc baro_bias khi Drone còn nằm yên DƯỚI ĐẤT (!isArmed).
    // Khi đã cất cánh (isArmed == true), baro_bias giữ cố định để nhiễu MT-06 không bao giờ làm bẩn Baro!
    if (!isArmed && hasNewBaro && isLidarTrusted && cleanLidarAlt < LIDAR_FADE_START) {
        baro_bias += 0.05f * ((baroAlt_m - cleanLidarAlt) - baro_bias);
    }
    float clean_baroAlt_m = baroAlt_m - baro_bias;

    // -------------------------------------------------------------------------
    // 6. HIỆU CHỈNH KALMAN ĐỘC LẬP THEO ĐÚNG NHỊP TỪNG CẢM BIẾN (KHÔNG ĐẬP 500Hz)
    // -------------------------------------------------------------------------
    if (hasNewLidar) {
        last_lidar_time = lidarTimestamp;
        if (isTiltSafe && isLidarTrusted && lidar_blend_ratio > 0.02f) {
            kalmanZ.update(cleanLidarAlt, R_LIDAR_NOISE / lidar_blend_ratio);
        }
    }
    if (hasNewBaro) {
        last_baro_time = baroTimestamp;
        float baroBlendRatio = 1.0f - lidar_blend_ratio;
        if (isTiltSafe && baroBlendRatio > 0.02f) {
            // Tôn trọng Z_BARO_NOISE từ GCS, chỉ chặn ngưỡng sàn an toàn số học 0.005f
            float effectiveBaroR = fmaxf(kalmanZ.getR(), 0.005f);
            kalmanZ.update(clean_baroAlt_m, effectiveBaroR / baroBlendRatio);
        }
    }

    // Nếu đang Disarmed (dưới đất): Luôn reset bộ điều khiển PID (khâu I) để tránh tích lũy ga
    if (!isArmed) {
        resetController();
    }
}

// =======================================================================
// HÀM Tbổ sung : CĂN BẬC HAI (SQUARE ROOT CONTROLLER)
// =======================================================================
float AltHold::sqrtController(float error, float kp, float accel_max) {
    if (kp <= 0.0f || accel_max <= 0.0f) return 0.0f;

    // Tính điểm ngưỡng sai lệch (mét) để chuyển giao giữa vùng phanh và vùng tuyến tính
    float error_th = accel_max / (kp * kp);

    if (error > error_th) {
        return sqrt(2.0f * accel_max * (error - (error_th / 2.0f)));
    } 
    else if (error < -error_th) {
        return -sqrt(2.0f * accel_max * (-error - (error_th / 2.0f)));
    } 
    else {
        return kp * error;
    }
}

// BƯỚC 2: TÍNH TOÁN ĐẦU RA LỰC ĐẨY TỪ TỐC ĐỘ LEO MỤC TIÊU & BÙ GA ANGLE BOOST
float AltHold::updateZController(float target_climb_speed, float dt, float roll_deg, float pitch_deg) {
    float measured_climb_speed = kalmanZ.getVelocity(); 

    // 1. Tính toán góc nghiêng tổng hợp ngay đầu hàm
    float rollRad  = roll_deg  * (PI / 180.0f);
    float pitchRad = pitch_deg * (PI / 180.0f);
    float cos_tilt = cosf(rollRad) * cosf(pitchRad);
    cos_tilt = constrain(cos_tilt, 0.866f, 1.0f); // Giới hạn an toàn tối đa 30 độ (cos(30°) = 0.866)

    // =======================================================================
    // BƯỚC 1: BỘ ĐIỀU KHIỂN VẬN TỐC VÒNG TRONG (VELOCITY PID CONTROLLER)
    // =======================================================================
    float climb_speed_error = target_climb_speed - measured_climb_speed;

    // 1. Khâu P: Phản ứng tức thời với sai lệch vận tốc hiện tại
    float p_term_throttle = PID_ALT_P * climb_speed_error;

    // 2. Khâu I: Tích lũy sai số theo thời gian để thắng trọng lực / bù tải pin yếu
    // Đóng băng hoàn toàn cả 2 chiều khi nghiêng > 15 độ (cos_tilt <= 0.96f)
    // Giữ nguyên mức ga cân bằng tĩnh của trạng thái lơ lửng, chống cả xả âm lẫn tích dương vọt lố!
    if (cos_tilt > 0.96f) {
        climb_speed_error_sum += climb_speed_error * dt;
    }
    
    // Khóa chống bão hòa tích phân (Anti-windup Limit) sử dụng trực tiếp PID_ALT_I_MAX từ Config.h
    float alt_i_throttle = PID_ALT_I * climb_speed_error_sum;
    
    if (alt_i_throttle > PID_ALT_I_MAX) {
        alt_i_throttle = PID_ALT_I_MAX;
        if (PID_ALT_I > 0.0001f) climb_speed_error_sum = PID_ALT_I_MAX / PID_ALT_I;
    } else if (alt_i_throttle < -PID_ALT_I_MAX) {
        alt_i_throttle = -PID_ALT_I_MAX;
        if (PID_ALT_I > 0.0001f) climb_speed_error_sum = -PID_ALT_I_MAX / PID_ALT_I;
    }

    // 3. Khâu D (Hãm rung dọc): Đạo hàm vận tốc thực tế + Lọc mượt PT1 ~10Hz để diệt gai vi phân 500Hz
    float raw_vertical_accel = (measured_climb_speed - previous_climb_speed) / dt;
    previous_climb_speed = measured_climb_speed;
    float d_lpf_alpha = dt / (0.016f + dt);
    smooth_vertical_accel_mps2 += d_lpf_alpha * (raw_vertical_accel - smooth_vertical_accel_mps2);
    float d_term_throttle = -PID_ALT_D * smooth_vertical_accel_mps2;

    // 4. Tổng hợp ga bù trừ của bộ PID
    float pid_throttle_a = p_term_throttle + alt_i_throttle + d_term_throttle;

    // =======================================================================
    // BƯỚC 2: FEEDFORWARD (GA LƠ LỬNG), ANGLE BOOST BÙ GÓC NGHIÊNG & GIỚI HẠN ESC
    // =======================================================================
    // 1. Bù ga góc nghiêng (Angle Boost):
    // Nhân hệ số thực nghiệm 2.0f để bù cả hình học cos(tilt) lẫn sụt áp pin & tổn hao cánh nghiêng (~93us ở 25 độ)
    float active_hover_thrust = hover_throttle - 1000.0f;
    if (active_hover_thrust < 100.0f) active_hover_thrust = 100.0f;
    float angle_boost = (active_hover_thrust * 2.0f) * ((1.0f / cos_tilt) - 1.0f);

    // Tổng hợp ga cơ sở cuối cùng: Ga lơ lửng + PID Z + Angle Boost
    float final_throttle = hover_throttle + pid_throttle_a + angle_boost;
    
    // =======================================================================
    // BƯỚC 3: THUẬT TOÁN HỌC GA LƠ LỬNG ĐỘNG (DYNAMIC LEARNING LPF)
    // =======================================================================
    // Chỉ học khi drone đang lơ lửng ổn định (cho phép nghiêng bù gió nhẹ < 8 độ, vì Angle Boost đã bù hình học)
    bool is_level           = (fabsf(roll_deg) < 8.0f) && (fabsf(pitch_deg) < 8.0f);
    bool is_stable_hover    = (fabsf(smooth_vertical_accel_mps2) < 0.8f);
    bool is_in_air          = (final_throttle > (PM_MOTOR_MIN_PWM + 150.0f));
    bool is_hover_requested = (fabsf(target_climb_speed) < 0.40f); // Nới ngưỡng 0.40 m/s tránh khóa học khi lệch tĩnh ±0.35m

    if (is_level && is_hover_requested && is_in_air && is_stable_hover && fabsf(measured_climb_speed) < 0.25f) {
        float learning_time_constant = 10.0f; 
        float alpha = dt / (learning_time_constant + dt);
        
        // Chuyển giao không nhiễu (Zero-Disturbance Transfer) từ khâu I sang hover_throttle:
        // Không cộng lẫn angle_boost, đồng thời khấu trừ phần đã học khỏi climb_speed_error_sum để tổng lực đẩy giữ nguyên!
        float target_hover = hover_throttle + alt_i_throttle;
        if (target_hover > 1150.0f && target_hover < 1650.0f) {
            float delta_hover = alpha * (target_hover - hover_throttle);
            hover_throttle += delta_hover;
            if (PID_ALT_I > 0.0001f) {
                climb_speed_error_sum -= (delta_hover / PID_ALT_I);
            }
        }
    }

    return constrain(final_throttle, PM_MOTOR_MIN_PWM, PM_MOTOR_MAX_PWM);
}


float AltHold::getEstimatedAltitude() {
    return kalmanZ.getAltitude();
}

float AltHold::getEstimatedVelocity() {
    return kalmanZ.getVelocity();
}

bool AltHold::isBiasDone() {
    return bias_done;
}

float AltHold::getBaroBias() {
    return baro_bias;
}

float AltHold::getHoverThrottle() {
    return hover_throttle;
}

void AltHold::setHoverThrottle(float hover_thr) {
    hover_throttle = hover_thr;
}

void AltHold::setKalmanQR(float q_accel, float r_baro) {
    kalmanZ.setQ(q_accel);
    kalmanZ.setR(r_baro);
}