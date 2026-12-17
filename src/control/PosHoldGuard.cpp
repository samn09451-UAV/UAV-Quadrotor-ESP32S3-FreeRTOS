#include "PosHoldGuard.h"
#include <math.h>

namespace {
    constexpr double DEG_TO_RAD_D = 0.017453292519943295;
    constexpr double RAD_TO_DEG_D = 57.29577951308232;
}

PosHoldGuard::PosHoldGuard() {
    resetHome();
    reset();
}

void PosHoldGuard::resetHome() {
    home_is_set = false;
    home_latitude = 0.0;
    home_longitude = 0.0;
    meters_per_radian_lat = 6371000.0;
    meters_per_radian_lon = 6371000.0;
}

void PosHoldGuard::reset() {
    prev_velNorth_mps   = 0.0f;
    prev_velEast_mps    = 0.0f;
    filtered_accelNorth = 0.0f;
    filtered_accelEast  = 0.0f;
    is_prev_vel_valid   = false;
}

// =============================================================================
// A. CHUYỂN ĐỔI TỌA ĐỘ MỐC HOME CHUẨN ELLIPSOID WGS84
// =============================================================================
void PosHoldGuard::setHomeGPS(double lat, double lon) {
    const double a  = 6378137.0;          // Bán trục lớn Trái Đất (m)
    const double e2 = 0.00669437999014;   // Độ lệch tâm thứ nhất bình phương

    double phiRad = lat * DEG_TO_RAD_D;
    double sinPhi = sin(phiRad);
    double W      = 1.0 - e2 * sinPhi * sinPhi;
    double sqrtW  = sqrt(W);

    meters_per_radian_lat = a * (1.0 - e2) / (W * sqrtW); // Bán kính kinh tuyến
    meters_per_radian_lon = (a / sqrtW) * cos(phiRad);    // Bán kính vòng vĩ tuyến

    home_latitude  = lat;
    home_longitude = lon;
    home_is_set    = true;
}

void PosHoldGuard::gpsToLocalMeters(double lat, double lon, float &outNorth_m, float &outEast_m) const {
    if (!home_is_set) {
        outNorth_m = 0.0f;
        outEast_m  = 0.0f;
        return;
    }
    outNorth_m = (float)((lat - home_latitude)  * DEG_TO_RAD_D * meters_per_radian_lat);
    outEast_m  = (float)((lon - home_longitude) * DEG_TO_RAD_D * meters_per_radian_lon);
}

void PosHoldGuard::localMetersToGps(float inNorth_m, float inEast_m, double &outLat, double &outLon) const {
    if (!home_is_set || meters_per_radian_lon < 1000.0) {
        outLat = 0.0;
        outLon = 0.0;
        return;
    }
    outLat = home_latitude  + ((double)inNorth_m / meters_per_radian_lat) * RAD_TO_DEG_D;
    outLon = home_longitude + ((double)inEast_m  / meters_per_radian_lon) * RAD_TO_DEG_D;
}

// =============================================================================
// B. LỌC THÔNG THẤP LPF 5Hz CHO KHÂU VI PHÂN D
// =============================================================================
void PosHoldGuard::updateDerivativeFilter(float currentVelNorth_mps, float currentVelEast_mps,
                                         float dt, float lpfCutoffHz,
                                         float &outFilteredAccelNorth, float &outFilteredAccelEast) 
{
    if (!is_prev_vel_valid) {
        prev_velNorth_mps   = currentVelNorth_mps;
        prev_velEast_mps    = currentVelEast_mps;
        filtered_accelNorth = 0.0f;
        filtered_accelEast  = 0.0f;
        is_prev_vel_valid   = true;
    }

    // Đạo hàm gia tốc thô
    float rawAccelNorth = (currentVelNorth_mps - prev_velNorth_mps) / dt;
    float rawAccelEast  = (currentVelEast_mps  - prev_velEast_mps)  / dt;
    prev_velNorth_mps   = currentVelNorth_mps;
    prev_velEast_mps    = currentVelEast_mps;

    // Lọc thông thấp 1 cực (1-pole Low-Pass Filter)
    float rc = (lpfCutoffHz > 0.0f) ? (1.0f / (6.28318531f * lpfCutoffHz)) : 0.0f;
    float alpha = dt / (rc + dt);

    filtered_accelNorth += alpha * (rawAccelNorth - filtered_accelNorth);
    filtered_accelEast  += alpha * (rawAccelEast  - filtered_accelEast);

    outFilteredAccelNorth = filtered_accelNorth;
    outFilteredAccelEast  = filtered_accelEast;
}

// =============================================================================
// C. CHỐT CHẶN AN TOÀN KHOẢNG CÁCH (EMERGENCY RELOCK - 50m)
// =============================================================================
bool PosHoldGuard::checkEmergencyRelockRequired(float errorDistance_m, float maxAllowedError_m) const {
    return (errorDistance_m > maxAllowedError_m);
}

// =============================================================================
// D. CƠ CHẾ CLAMPING ANTI-WINDUP 2D (CHỐNG TRÀN TÍCH PHÂN KHI GIÓ TO)
// =============================================================================
bool PosHoldGuard::shouldAllowIntegral(float velErrN, float velErrE,
                                      float totalAccelN, float totalAccelE,
                                      float maxEffectiveAccel) const 
{
    float totalAccelMag = sqrtf(totalAccelN * totalAccelN + totalAccelE * totalAccelE);
    bool isMaxLeanReached = (totalAccelMag > maxEffectiveAccel);

    // Tích vô hướng: Kiểm tra chiều của sai số vận tốc và chiều của tổng gia tốc
    float dotProduct = velErrN * totalAccelN + velErrE * totalAccelE;

    // Chỉ cho phép tích phân khi:
    //  1. Chưa bão hòa gia tốc (!isMaxLeanReached)
    //  2. HOẶC đang bão hòa nhưng sai số đang giúp GIẢM bão hòa (dotProduct < 0)
    return (!isMaxLeanReached || dotProduct < 0.0f);
}
