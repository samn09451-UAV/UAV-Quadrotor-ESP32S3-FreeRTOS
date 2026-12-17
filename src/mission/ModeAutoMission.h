#ifndef MODE_AUTO_MISSION_H
#define MODE_AUTO_MISSION_H

#include "MissionTypes.h"
#include "MissionMath.h"
#include "MissionGuard.h"
#include "MissionManager.h"
#include "../control/modes/FlightMode.h"
#include "../control/PosHold.h"
#include "../control/alt_hold.h"
#include "../control/Controller.h"
#include "../drivers/RC_Receiver.h"
#include <Arduino.h>

// =============================================================================
//      LỚP ĐIỀU KHIỂN BAY TỰ HÀNH AUTO MISSION (THUẦN KHIẾT ĐIỀU KHIỂN BAY)
// =============================================================================
// Lưu trữ Waypoint & Flash NVS được tách hoàn toàn sang MissionManager (PX4 dataman style).
// Khi chuyển STANDBY -> TAKEOFF, ModeAutoMission chốt cứng _flightSlot (Lock-free).
// =============================================================================

class ModeAutoMission : public FlightMode {
public:
    static const uint8_t MAX_WP = MissionManager::MAX_WP;

private:
    uint8_t         _currentWpIndex;

    // Trạng thái máy hữu hạn FSM
    MissionState    _currentState;

    // Các biến đo lường cảm biến hiện tại (_cur...)
    float           _curNorth_m;
    float           _curEast_m;
    float           _curAlt_m;
    float           _curVn_mps;
    float           _curVe_mps;
    float           _curVz_mps;
    float           _currentYawDeg;
    float           _groundSpeed_mps;
    bool            _isKalmanHealthy;

    // Các biến mục tiêu cần đạt tới (_target...)
    float           _targetNorth_m;
    float           _targetEast_m;
    float           _targetAlt_m;
    float           _targetVz_mps;
    float           _targetHeadingDeg;
    float           _targetYawRate_dps;

    // Các bộ đếm thời gian
    uint32_t        _holdStartTime_ms;
    uint32_t        _touchdownStartTime_ms;
    uint32_t        _alignStartTime_ms;      // Timeout chống kẹt xoay mũi (6s)
    uint32_t        _wpSettleStartTime_ms;   // Timeout chống kẹt hãm tốc khi gió lớn (HOLD/LAND/RTL)

    // Cờ an toàn: Khóa sau hạ cánh, Failsafe RTL, và bảo vệ thoát mặt đất khi TAKEOFF
    bool            _isLandedLocked;
    bool            _isFailsafeRtlActive;
    bool            _hasClearedGround;

    // Bộ giám sát an toàn
    MissionGuard    _guard;

    // Các hàm xử lý FSM nội bộ
    void handleState_Standby();
    void handleState_Takeoff(float dt);
    void handleState_AlignHeading();
    void handleState_FlyToWp(float dt);
    void handleState_HoldAtWp();
    void handleState_ReturnHome(float dt);
    void handleState_Landing(float dt);
    void handleState_Landed();

    void advanceToNextWaypoint();

public:
    ModeAutoMission();

    // Kế thừa từ FlightMode
    void setupMode() override;
    void run(const RCData& rcData, float roll_est, float pitch_est,
             float gyroX, float gyroY, float gyroZ, float dt) override;
    void exitMode() override;

    // Getters phục vụ Telemetry GCS & Giám sát an toàn
    MissionState getCurrentState() const { return _currentState; }
    uint8_t      getCurrentWpIndex() const { return _currentWpIndex; }
    uint8_t      getTotalWaypoints() const { return missionManager.getActiveCount(); }
    float        getTargetNorth() const { return _targetNorth_m; }
    float        getTargetEast() const { return _targetEast_m; }
    float        getTargetAlt() const { return _targetAlt_m; }
    float        getTargetVz() const { return _targetVz_mps; }
    float        getTargetYawRate() const { return _targetYawRate_dps; }
    float        getTargetHeadingDeg() const { return _targetHeadingDeg; }
    bool         isLandedLocked() const { return _isLandedLocked; }
    void         unlockLanded() { _isLandedLocked = false; _isFailsafeRtlActive = false; }

    // Kích hoạt tự động quay về Home & Hạ cánh khi mất sóng RC trong lúc bay Mission
    bool         triggerFailsafeRTL();
    void         clearFailsafeRTL() { _isFailsafeRtlActive = false; }
    bool         isFailsafeRTLActive() const { return _isFailsafeRtlActive; }
};

extern ModeAutoMission modeAutoMission;

#endif // MODE_AUTO_MISSION_H
