#ifndef POS_HOLD_GUARD_H
#define POS_HOLD_GUARD_H

#include <Arduino.h>

// =============================================================================
//               LỚP 2: BỘ GIÁM SÁT & ÁO GIÁP BẢO VỆ (SAFETY GUARD)
// =============================================================================
// NGUYÊN TẮC THIẾT KẾ:
//  - Đây là lớp "áo giáp" bọc xung quanh bộ điều khiển cốt lõi (Core Controller).
//  - Đảm nhận các bài toán thực tế ngoài trời:
//       1. Chuyển đổi tọa độ GPS chuẩn Ellipsoid WGS84 (khử sai số 0.5%).
//       2. Lọc thông thấp LPF 5Hz cho khâu D (chống nóng motor và rít rung frame).
//       3. Cầu chì khoảng cách khẩn cấp (Emergency Relock khi lệch > 50m).
//       4. Cơ chế Anti-Windup Clamping bảo vệ khâu tích phân I khi gió to.
// =============================================================================

class PosHoldGuard {
private:
    // ---- 1. Tọa độ WGS84 ----
    bool    home_is_set           = false;
    double  home_latitude         = 0.0;
    double  home_longitude        = 0.0;
    double  meters_per_radian_lat = 6371000.0;
    double  meters_per_radian_lon = 6371000.0;

    // ---- 2. Bộ lọc LPF cho khâu D ----
    float   prev_velNorth_mps     = 0.0f;
    float   prev_velEast_mps      = 0.0f;
    float   filtered_accelNorth   = 0.0f;
    float   filtered_accelEast    = 0.0f;
    bool    is_prev_vel_valid     = false;

public:
    PosHoldGuard();

    void reset();

    // ---- A. CHUYỂN ĐỔI TỌA ĐỘ ----
    void setHomeGPS(double lat, double lon);
    void resetHome();
    bool isHomeSet() const { return home_is_set; }
    void gpsToLocalMeters(double lat, double lon, float &outNorth_m, float &outEast_m) const;
    void localMetersToGps(float inNorth_m, float inEast_m, double &outLat, double &outLon) const;

    // ---- B. LỌC THÔNG THẤP LPF 5Hz CHO KHÂU D ----
    void updateDerivativeFilter(float currentVelNorth_mps, float currentVelEast_mps,
                                float dt, float lpfCutoffHz,
                                float &outFilteredAccelNorth, float &outFilteredAccelEast);

    // ---- C. CHỐT CHẶN AN TOÀN KHOẢNG CÁCH (EMERGENCY RELOCK - 50m) ----
    bool checkEmergencyRelockRequired(float errorDistance_m, float maxAllowedError_m) const;

    // ---- D. KIỂM TRA ĐIỀU KIỆN TÍCH PHÂN KHÂU I (ANTI-WINDUP CLAMPING) ----
    bool shouldAllowIntegral(float velErrN, float velErrE,
                             float totalAccelN, float totalAccelE,
                             float maxEffectiveAccel) const;
};

#endif // POS_HOLD_GUARD_H
