#include "PositionControllerCore.h"
#include <math.h>

namespace {
    constexpr float GRAVITY_MS2  = 9.80665f;
    constexpr float DEG_TO_RAD_F = 0.017453292519943295f;
    constexpr float RAD_TO_DEG_F = 57.29577951308232f;
}

PositionControllerCore::PositionControllerCore() {
    reset();
}

void PositionControllerCore::reset() {
    iTermNorth_mps2 = 0.0f;
    iTermEast_mps2  = 0.0f;
}

// =============================================================================
// THUẬT TOÁN HÃM CĂN BẬC HAI (SQRT CONTROLLER)
// =============================================================================
float PositionControllerCore::sqrtVelocityController(float error_m, float kp, float max_accel_mps2) {
    if (kp <= 0.0f || max_accel_mps2 <= 0.0f) return 0.0f;

    // Ngưỡng chuyển giao giữa vùng tỷ lệ tuyến tính P và vùng căn bậc hai
    float linearThreshold = max_accel_mps2 / (kp * kp);

    if (error_m > linearThreshold) {
        return sqrtf(2.0f * max_accel_mps2 * (error_m - 0.5f * linearThreshold));
    } else if (error_m < -linearThreshold) {
        return -sqrtf(2.0f * max_accel_mps2 * (-error_m - 0.5f * linearThreshold));
    } else {
        return kp * error_m; // Sai số nhỏ: bám theo đường thẳng P thông thường
    }
}

// =============================================================================
// VÒNG 1: TỪ SAI SỐ VỊ TRÍ (m) ──> VẬN TỐC MONG MUỐN (m/s)
// =============================================================================
void PositionControllerCore::computeDesiredVelocity(float errorNorth_m, float errorEast_m,
                                                    float posKp, float maxBrakingAccel_mps2, float maxVelocity_mps,
                                                    float &outDesiredVelNorth_mps, float &outDesiredVelEast_mps,
                                                    float &outDvDe_slope) 
{
    float errorDistance = sqrtf(errorNorth_m * errorNorth_m + errorEast_m * errorEast_m);

    if (errorDistance < 0.001f) {
        outDesiredVelNorth_mps = 0.0f;
        outDesiredVelEast_mps  = 0.0f;
        outDvDe_slope          = posKp;
        return;
    }

    // 1. Tính tốc độ giảm dần theo luật căn bậc hai
    float speed = sqrtVelocityController(errorDistance, posKp, maxBrakingAccel_mps2);
    outDvDe_slope = posKp; 

    if (speed >= maxVelocity_mps) { 
        speed = maxVelocity_mps; 
        outDvDe_slope = 0.0f;
    } else if (posKp > 0.0f && errorDistance > (maxBrakingAccel_mps2 / (posKp * posKp))) { 
        outDvDe_slope = maxBrakingAccel_mps2 / fmaxf(speed, 0.1f);
    }

    // 2. Chiếu tốc độ lên 2 trục Bắc - Đông theo vector đơn vị hướng về mục tiêu
    float unitDirNorth = errorNorth_m / errorDistance;
    float unitDirEast  = errorEast_m  / errorDistance;

    outDesiredVelNorth_mps = unitDirNorth * speed;
    outDesiredVelEast_mps  = unitDirEast  * speed;
}

// =============================================================================
// VÒNG 2: TỪ SAI SỐ VẬN TỐC (m/s) ──> GIA TỐC YÊU CẦU (m/s²)
// =============================================================================
void PositionControllerCore::computeDesiredAcceleration(
    float velErrorNorth_mps, float velErrorEast_mps,
    float feedbackAccelNorth_mps2, float feedbackAccelEast_mps2,
    float kP, float kI, float kD,
    float dt, bool allowIntegralAccumulation,
    float maxIntegralAccel_mps2,
    float &outAccelNorth_mps2, float &outAccelEast_mps2,
    float &outITermNorth_mps2, float &outITermEast_mps2)
{
    // 1. Khâu P Vận tốc
    float pTermNorth = kP * velErrorNorth_mps;
    float pTermEast  = kP * velErrorEast_mps;

    // 2. Khâu D (Đạo hàm)
    float dTermNorth = -kD * feedbackAccelNorth_mps2;
    float dTermEast  = -kD * feedbackAccelEast_mps2;

    // 3. Khâu I (Tích phân)
    if (allowIntegralAccumulation && kI > 0.0f) {
        iTermNorth_mps2 += kI * velErrorNorth_mps * dt;
        if (iTermNorth_mps2 > maxIntegralAccel_mps2)       iTermNorth_mps2 = maxIntegralAccel_mps2;
        else if (iTermNorth_mps2 < -maxIntegralAccel_mps2) iTermNorth_mps2 = -maxIntegralAccel_mps2;

        iTermEast_mps2 += kI * velErrorEast_mps * dt;
        if (iTermEast_mps2 > maxIntegralAccel_mps2)        iTermEast_mps2 = maxIntegralAccel_mps2;
        else if (iTermEast_mps2 < -maxIntegralAccel_mps2)  iTermEast_mps2 = -maxIntegralAccel_mps2;
    }

    outITermNorth_mps2 = iTermNorth_mps2;
    outITermEast_mps2  = iTermEast_mps2;

    // 4. Tổng hợp Gia tốc thuần PID = P + I + D
    outAccelNorth_mps2 = pTermNorth + outITermNorth_mps2 + dTermNorth;
    outAccelEast_mps2  = pTermEast  + outITermEast_mps2  + dTermEast;
}

// =============================================================================
// VÒNG 3: TỪ GIA TỐC TRÁI ĐẤT (m/s²) ──> GÓC NGHIÊNG ROLL / PITCH (°)
// =============================================================================
void PositionControllerCore::convertAccelerationToTilt(
    float accelNorth_mps2, float accelEast_mps2,
    float currentYawDeg, float maxLeanAngleDeg,
    bool pitchNoseDownPositive,
    float &outTargetRollDeg, float &outTargetPitchDeg)
{
    float yawRad = currentYawDeg * DEG_TO_RAD_F;
    float cosYaw = cosf(yawRad);
    float sinYaw = sinf(yawRad);

    // 1. Xoay vector gia tốc từ Trái Đất (Bắc/Đông) sang Thân Drone (Tiến/Phải)
    float accelBodyForward =  accelNorth_mps2 * cosYaw + accelEast_mps2 * sinYaw;
    float accelBodyRight   = -accelNorth_mps2 * sinYaw + accelEast_mps2 * cosYaw;

    float maxLeanAngleRad = maxLeanAngleDeg * DEG_TO_RAD_F;
    float pitchSign = pitchNoseDownPositive ? 1.0f : -1.0f;

    // 2. Tính góc Pitch
    float pitchRad = constrain(pitchSign * atan2f(accelBodyForward, GRAVITY_MS2),
                               -maxLeanAngleRad, maxLeanAngleRad);

    // 3. Tính góc Roll
    float rollRad  = constrain(atan2f(accelBodyRight * cosf(pitchRad), GRAVITY_MS2),
                               -maxLeanAngleRad, maxLeanAngleRad);

    outTargetPitchDeg = pitchRad * RAD_TO_DEG_F;
    outTargetRollDeg  = rollRad  * RAD_TO_DEG_F;
}
