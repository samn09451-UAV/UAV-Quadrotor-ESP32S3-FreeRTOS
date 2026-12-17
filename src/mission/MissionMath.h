#ifndef MISSION_MATH_H
#define MISSION_MATH_H

#include <Arduino.h>
#include <math.h>

// =============================================================================
//           THƯ VIỆN TOÁN HỌC ĐIỀU HƯỚNG TỰ HÀNH (STATELESS PURE MATH)
// =============================================================================

class MissionMath {
public:
    // 1. Giới hạn góc lệch về khoảng [-180, +180] độ (Chống tràn góc Yaw)
    static inline float wrap180(float angleDeg) {
        while (angleDeg > 180.0f)  angleDeg -= 360.0f;
        while (angleDeg < -180.0f) angleDeg += 360.0f;
        return angleDeg;
    }

    // 2. Tính khoảng cách 2D Euclidean trên mặt phẳng Bắc - Đông (m)
    static inline float getDistance2D(float curN, float curE, float targetN, float targetE) {
        float dN = targetN - curN;
        float dE = targetE - curE;
        return sqrtf(dN * dN + dE * dE);
    }

    // 3. Tính vận tốc mặt đất tổng hợp 2D (m/s)
    static inline float getGroundSpeed(float velN, float velE) {
        return sqrtf(velN * velN + velE * velE);
    }

    // 4. Tính góc phương vị mục tiêu (Bearing) từ Drone đến Waypoint (-180..+180 độ)
    // 0 deg = Bắc (Trục N), +90 deg = Đông (Trục E), ±180 deg = Nam, -90 deg = Tây
    static inline float getBearingDeg(float curN, float curE, float targetN, float targetE) {
        float dN = targetN - curN;
        float dE = targetE - curE;
        if (fabsf(dN) < 1e-4f && fabsf(dE) < 1e-4f) {
            return 0.0f;
        }
        float bearingRad = atan2f(dE, dN); // dE là trục tung Đông, dN là trục hoành Bắc
        return bearingRad * RAD_TO_DEG;
    }

    // 5. Tính tốc độ quay Yaw mục tiêu (deg/s) với Vùng chết (Deadzone) và Giới hạn bão hòa
    // Mặc định: Kp = 1.2, Deadzone = 2.0 độ, MaxYawRate = 45.0 deg/s (Có thể tùy biến từ GCS)
    static inline float calculateTargetYawRate(float targetHeadingDeg, float currentYawDeg,
                                               float kp = 1.2f,
                                               float deadzoneDeg = 2.0f,
                                               float maxYawRate_dps = 45.0f) {
        float errorHeadingDeg = wrap180(targetHeadingDeg - currentYawDeg);

        // Vùng chết: Triệt tiêu hiện tượng lắc mũi (Hunting) khi hướng đã gần đúng
        if (fabsf(errorHeadingDeg) <= deadzoneDeg) {
            return 0.0f;
        }

        // Điều khiển tỷ lệ P
        float targetRate = errorHeadingDeg * kp;

        // Giới hạn bão hòa tốc độ quay tối đa để giữ cân bằng động lực học
        return constrain(targetRate, -maxYawRate_dps, maxYawRate_dps);
    }
};

#endif // MISSION_MATH_H
