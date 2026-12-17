#ifndef MISSION_GUARD_H
#define MISSION_GUARD_H

#include "MissionTypes.h"
#include "MissionMath.h"
#include <Arduino.h>
#include <math.h>

enum class FenceCheckResult : uint8_t {
    FENCE_OK = 0,
    ERR_NO_HOME,
    ERR_INVALID_COORD,
    ERR_DIST_EXCEEDED,
    ERR_ALT_EXCEEDED
};

// =============================================================================
//           BỘ CỔNG AN TOÀN VẬT LÝ VÀ CHUYỂN TRẠNG THÁI (SAFETY GATES)
// =============================================================================

class MissionGuard {
public:
    // 1. Cổng kiểm tra tiền cất cánh (Pre-takeoff Safety Gate)
    // Điều kiện: GPS/Kalman khỏe mạnh, sai số vị trí sigma <= 0.8m, và đã có ít nhất 1 điểm nạp từ GCS
    static inline bool isReadyForTakeoff(bool isKalmanHealthy, float posSigma_m, uint8_t totalWaypoints) {
        return (isKalmanHealthy && (posSigma_m <= 0.8f) && (totalWaypoints > 0));
    }

    // 2. Cổng kiểm tra hoàn thành cất cánh (Takeoff Completion Gate)
    // Hoàn thành khi: Độ cao đã chạm tới ngưỡng (|errorAlt| <= 0.20m) VÀ vận tốc leo đã hãm lại (|Vz| <= 0.30 m/s)
    // HOẶC Drone đã chạm hoặc vượt qua độ cao mục tiêu (curAlt >= targetAlt) với vận tốc không quá lớn (Vz <= 0.35 m/s)
    static inline bool isTakeoffComplete(float curAlt_m, float targetAlt_m, float curVz_mps) {
        bool nearTargetWithLowSpeed = (fabsf(targetAlt_m - curAlt_m) <= 0.20f && fabsf(curVz_mps) <= 0.30f);
        bool reachedTargetAltitude  = (curAlt_m >= targetAlt_m && curVz_mps <= 0.35f);
        return (nearTargetWithLowSpeed || reachedTargetAltitude);
    }
    
    // 3. Cổng kiểm tra đã đồng chỉnh góc mũi (Heading Alignment Gate)
    // Điều kiện: Sai lệch góc giữa mũi Drone và Waypoint <= 8.0 độ (tránh lê thê đoạn đuôi cuối)
    static inline bool isHeadingAligned(float curYawDeg, float targetHeadingDeg) {
        float errorDeg = fabsf(curYawDeg - targetHeadingDeg);
        while (errorDeg > 180.0f) errorDeg = fabsf(errorDeg - 360.0f);
        return (errorDeg <= 8.0f);
    }

    // 4a. Cổng chạm điểm bay xuyên (Fly-through: ACTION_WAYPOINT không cài chờ stayTime <= 0.05s)
    // Chuẩn ArduPilot/PX4: chỉ cần lọt vào bán kính chấp nhận, KHÔNG ép phanh vận tốc
    static inline bool isFlyThroughReached(float dist2D_m, float acceptanceRadius_m) {
        float effectiveRadius = fmaxf(acceptanceRadius_m, 1.0f);
        return (dist2D_m <= effectiveRadius);
    }

    // 4b. Cổng chạm điểm dừng chính xác (HOLD / WAYPOINT có delay > 0 / LAND / RETURN_HOME)
    // Nhánh nhanh: dist <= max(R, 1.5m) VÀ speed <= 0.60 m/s
    // Nhánh chống treo khi gió lớn: ở trong vùng <= 2.5m liên tục >= 6s (speed <= 1.0 m/s) hoặc >= 10s
    static inline bool isPrecisionStopReached(float dist2D_m, float groundSpeed_mps,
                                              float acceptanceRadius_m,
                                              uint32_t &settleStartTime_ms, uint32_t now_ms) {
        float stopRadius = fmaxf(acceptanceRadius_m, 1.5f);
        if (dist2D_m <= stopRadius && groundSpeed_mps <= 0.60f) {
            settleStartTime_ms = 0;
            return true;
        }

        float nearZoneRadius = fmaxf(stopRadius, 2.5f);
        if (dist2D_m <= nearZoneRadius) {
            if (settleStartTime_ms == 0) {
                settleStartTime_ms = now_ms;
            } else {
                uint32_t elapsed = now_ms - settleStartTime_ms;
                if ((elapsed >= 6000 && groundSpeed_mps <= 1.0f) || elapsed >= 10000) {
                    settleStartTime_ms = 0;
                    return true;
                }
            }
        } else {
            settleStartTime_ms = 0;
        }
        return false;
    }

    // 5. Cổng phát hiện tiếp đất kép có bộ lọc thời gian 400ms (Double Touchdown Detector)
    // Điều kiện: Độ cao <= 0.25m VÀ |Vz| <= 0.12 m/s liên tục trong 400ms để lọc nhiễu Ground Effect
    static inline bool checkLandingComplete(float curAlt_m, float curVz_mps, uint32_t &touchdownStartTime_ms, uint32_t now_ms) {
        if (curAlt_m <= 0.25f && fabsf(curVz_mps) <= 0.12f) {
            if (touchdownStartTime_ms == 0) {
                touchdownStartTime_ms = now_ms; // Bắt đầu đếm thời gian chạm đất
            } else if ((now_ms - touchdownStartTime_ms) >= 400) {
                return true; // Đã tiếp đất vững chắc liên tục 400ms
            }
        } else {
            touchdownStartTime_ms = 0; // Reset đồng hồ nếu có dao động hoặc nảy lên
        }
        return false;
    }

    // 6. Cổng Hàng rào địa lý an toàn (Geofence Check — chống bay nhầm lộ trình cũ ở sân khác)
    template <typename ToLocalFn>
    static inline FenceCheckResult checkGeofence(const MissionWaypoint* wps, uint8_t total,
                                                 bool hasHome, float maxFenceM, float maxAltM,
                                                 ToLocalFn toLocalFn, float &outWorstValue) {
        outWorstValue = 0.0f;
        if (!hasHome) return FenceCheckResult::ERR_NO_HOME;
        if (!wps || total == 0) return FenceCheckResult::ERR_INVALID_COORD;

        for (uint8_t i = 0; i < total; i++) {
            const MissionWaypoint &wp = wps[i];
            if (wp.alt_m > maxAltM) {
                outWorstValue = wp.alt_m;
                return FenceCheckResult::ERR_ALT_EXCEEDED;
            }
            if (wp.action == (uint8_t)WaypointAction::ACTION_WAYPOINT ||
                wp.action == (uint8_t)WaypointAction::ACTION_HOLD ||
                wp.action == (uint8_t)WaypointAction::ACTION_LAND) {
                if (wp.lat_e7 == 0 && wp.lon_e7 == 0) {
                    return FenceCheckResult::ERR_INVALID_COORD;
                }
                float wpN = 0.0f, wpE = 0.0f;
                toLocalFn((double)wp.lat_e7 * 1e-7, (double)wp.lon_e7 * 1e-7, wpN, wpE);
                float d = MissionMath::getDistance2D(0.0f, 0.0f, wpN, wpE);
                if (d > outWorstValue) outWorstValue = d;
                if (d > maxFenceM) {
                    return FenceCheckResult::ERR_DIST_EXCEEDED;
                }
            }
        }
        return FenceCheckResult::FENCE_OK;
    }
};

#endif // MISSION_GUARD_H
