#include "ModeAutoMission.h"
#include "../config/Config.h"
#include "../config/DebugUtils.h"
#include "../system/SensorManager.h"
#include "../system/FlightTasks.h"
#include "../system/ParamManager.h"
#include "../drivers/EspNowManager.h"

ModeAutoMission modeAutoMission;

extern float currentYaw;
extern volatile bool isSystemArmed;

// =============================================================================
// CONSTRUCTOR
// =============================================================================
ModeAutoMission::ModeAutoMission()
    : _currentWpIndex(0),
      _currentState(MissionState::STANDBY),
      _curNorth_m(0.0f), _curEast_m(0.0f), _curAlt_m(0.0f),
      _curVn_mps(0.0f), _curVe_mps(0.0f), _curVz_mps(0.0f),
      _currentYawDeg(0.0f), _groundSpeed_mps(0.0f),
      _isKalmanHealthy(false),
      _targetNorth_m(0.0f), _targetEast_m(0.0f), _targetAlt_m(0.0f),
      _targetVz_mps(0.0f), _targetHeadingDeg(0.0f), _targetYawRate_dps(0.0f),
      _holdStartTime_ms(0), _touchdownStartTime_ms(0),
      _alignStartTime_ms(0), _wpSettleStartTime_ms(0),
      _isLandedLocked(false),
      _isFailsafeRtlActive(false),
      _hasClearedGround(false)
{
}

// =============================================================================
// setupMode(): Khởi tạo an toàn khi chuyển sang AUTO MISSION
// =============================================================================
void ModeAutoMission::setupMode() {
    if (_isLandedLocked) {
        DEBUG_PRINTLN("[AutoMission] CANH BAO: Khoa LANDED dang bat. Gat lai switch Ch8 hoac DISARM de reset.");
        _currentState = MissionState::STANDBY;
        return;
    }

    // Kiểm tra chế độ trước khi chuyển vào AUTO để truyền tiếp I-term mượt (Bumpless Transfer)
    const bool comingFromAltCtrl = isSystemArmed && (
        state.flightMode == ALTITUDE_HOLD_MODE ||
        state.flightMode == POSITION_HOLD_MODE ||
        state.flightMode == AUTO_MISSION_MODE
    );
    const bool comingFromPosCtrl = isSystemArmed && (
        state.flightMode == POSITION_HOLD_MODE ||
        state.flightMode == AUTO_MISSION_MODE
    );

    const float curAlt = altHold.getEstimatedAltitude();
    const bool enteringAirborne = isSystemArmed && (curAlt >= 0.35f || rc.getThrottle() >= 1150.0f);

    _currentState          = MissionState::STANDBY;
    _currentWpIndex        = 0;
    _holdStartTime_ms      = 0;
    _touchdownStartTime_ms = 0;
    _alignStartTime_ms     = 0;
    _wpSettleStartTime_ms  = 0;
    _isFailsafeRtlActive   = false;
    _hasClearedGround      = enteringAirborne;

    _targetVz_mps          = 0.0f;
    _targetHeadingDeg      = currentYaw;
    _targetYawRate_dps     = 0.0f;

    // Mở trần cầu chì PosHold từ 50m lên 150m để bay hành trình xa không bị relock nhầm
    posHold.tuning.maxPosError = 150.0f;

    // Chỉ xóa I-term khi vào từ mặt đất hoặc STABILIZE
    if (!comingFromAltCtrl) {
        altHold.resetController();
    }
    if (comingFromPosCtrl) {
        posHold.guard.reset();
        posHold.unlockPosition();
    } else {
        posHold.reset();
    }

    // Nếu gạt Ch8 vào AUTO khi đang bay trên không: nạp sẵn mục tiêu giữ chỗ dự phòng
    if (enteringAirborne) {
        _targetNorth_m = kalman2D_PosX.getPosition();
        _targetEast_m  = kalman2D_PosY.getPosition();
        _targetAlt_m   = fmaxf(curAlt, 0.5f);
        if (posHold.isHomeSet() && kalman2D_PosX.isHealthy() && kalman2D_PosY.isHealthy()) {
            posHold.lockAtCoordinates(_targetNorth_m, _targetEast_m);
        }
    } else {
        _targetNorth_m = 0.0f;
        _targetEast_m  = 0.0f;
        _targetAlt_m   = 0.0f;
    }

    DEBUG_PRINTF("[AutoMission] setupMode hoan tat. San sang thuc thi kich ban %u Waypoints.\n",
                 missionManager.getActiveCount());
}

// =============================================================================
// exitMode(): Dọn dẹp trạng thái an toàn khi thoát AUTO
// =============================================================================
void ModeAutoMission::exitMode() {
    posHold.tuning.maxPosError = 50.0f;
    _isFailsafeRtlActive       = false;
    _hasClearedGround          = false;

    posHold.unlockPosition();
    DEBUG_PRINTLN("[AutoMission] Da thoat ModeAutoMission an toan.");
}

// =============================================================================
// triggerFailsafeRTL(): Tự động quay về Home & Hạ cánh khi mất sóng RC lúc bay Mission
// =============================================================================
bool ModeAutoMission::triggerFailsafeRTL() {
    if (_currentState == MissionState::STANDBY || _currentState == MissionState::LANDED) {
        return false;
    }

    if (!_isFailsafeRtlActive) {
        _isFailsafeRtlActive = true;

        if (_currentState != MissionState::LANDING && _currentState != MissionState::RETURN_HOME) {
            _currentWpIndex = missionManager.getFlightCount();
            _targetNorth_m  = 0.0f;
            _targetEast_m   = 0.0f;
            _targetAlt_m    = fmaxf(_curAlt_m, fmaxf(_targetAlt_m, 2.0f));

            if (!_isKalmanHealthy) {
                _touchdownStartTime_ms = 0;
                _currentState          = MissionState::LANDING;
            } else {
                float distHome = MissionMath::getDistance2D(_curNorth_m, _curEast_m, 0.0f, 0.0f);
                if (distHome <= 1.5f) {
                    _touchdownStartTime_ms = 0;
                    _currentState          = MissionState::LANDING;
                } else {
                    _targetHeadingDeg     = MissionMath::getBearingDeg(_curNorth_m, _curEast_m, 0.0f, 0.0f);
                    posHold.lockAtCoordinates(_curNorth_m, _curEast_m);
                    _alignStartTime_ms    = millis();
                    _wpSettleStartTime_ms = 0;
                    _currentState         = MissionState::ALIGN_HEADING;
                }
            }
        }
    }
    return true;
}

// =============================================================================
// advanceToNextWaypoint(): Chuyển sang điểm kế tiếp hoặc Return Home nếu hết điểm
// =============================================================================
void ModeAutoMission::advanceToNextWaypoint() {
    _currentWpIndex++;
    const uint8_t flightTotal = missionManager.getFlightCount();

    if (_currentWpIndex >= flightTotal) {
        DEBUG_PRINTLN("[AutoMission] Da hoan thanh toan bo Waypoint -> Chuyen sang ALIGN_HEADING ve Home!");
        _targetNorth_m        = 0.0f;
        _targetEast_m         = 0.0f;
        _targetHeadingDeg     = MissionMath::getBearingDeg(_curNorth_m, _curEast_m, 0.0f, 0.0f);
        posHold.lockAtCoordinates(_curNorth_m, _curEast_m);
        _alignStartTime_ms    = millis();
        _wpSettleStartTime_ms = 0;
        _currentState         = MissionState::ALIGN_HEADING;
        return;
    }

    const MissionWaypoint &nextWp = missionManager.getFlightItem(_currentWpIndex);
    DEBUG_PRINTF("[AutoMission] Chuyen sang WP #%u: Act=%u, Lat=%.7f, Lon=%.7f\n",
                 _currentWpIndex, nextWp.action, (double)nextWp.lat_e7 * 1e-7, (double)nextWp.lon_e7 * 1e-7);

    if (nextWp.action == (uint8_t)WaypointAction::ACTION_TAKEOFF) {
        _targetAlt_m          = nextWp.alt_m;
        _wpSettleStartTime_ms = 0;
        _currentState         = MissionState::TAKEOFF;
    } else if (nextWp.action == (uint8_t)WaypointAction::ACTION_WAYPOINT ||
               nextWp.action == (uint8_t)WaypointAction::ACTION_HOLD ||
               nextWp.action == (uint8_t)WaypointAction::ACTION_LAND) {
        double targetLat = (double)nextWp.lat_e7 * 1e-7;
        double targetLon = (double)nextWp.lon_e7 * 1e-7;
        posHold.getLocalPosition(targetLat, targetLon, _targetNorth_m, _targetEast_m);

        _targetAlt_m          = nextWp.alt_m;
        _targetHeadingDeg     = MissionMath::getBearingDeg(_curNorth_m, _curEast_m, _targetNorth_m, _targetEast_m);
        posHold.lockAtCoordinates(_curNorth_m, _curEast_m);
        _alignStartTime_ms    = millis();
        _wpSettleStartTime_ms = 0;
        _currentState         = MissionState::ALIGN_HEADING;
    } else if (nextWp.action == (uint8_t)WaypointAction::ACTION_RETURN_HOME) {
        _targetNorth_m = 0.0f;
        _targetEast_m  = 0.0f;
        if (nextWp.alt_m >= 0.5f) {
            _targetAlt_m = fmaxf(_curAlt_m, nextWp.alt_m);
        }
        _targetHeadingDeg     = MissionMath::getBearingDeg(_curNorth_m, _curEast_m, 0.0f, 0.0f);
        posHold.lockAtCoordinates(_curNorth_m, _curEast_m);
        _alignStartTime_ms    = millis();
        _wpSettleStartTime_ms = 0;
        _currentState         = MissionState::ALIGN_HEADING;
    }
}

// =============================================================================
// CÁC HÀM XỬ LÝ 8 TRẠNG THÁI CỦA FSM
// =============================================================================

// CASE 0: STANDBY
void ModeAutoMission::handleState_Standby() {
    _targetVz_mps      = 0.0f;
    _targetYawRate_dps = 0.0f;
    _hasClearedGround  = false;

    uint8_t activeCount = 0;
    const MissionWaypoint* activeWps = missionManager.getActiveArray(activeCount);
    float posSigma = kalman2D_PosX.getPosSigma();

    // Kiểm tra cổng an toàn Pre-takeoff (Kalman khỏe, Sigma <= 0.8m, có Waypoint)
    if (_guard.isReadyForTakeoff(_isKalmanHealthy, posSigma, activeCount)) {
        // Kiểm tra Hàng rào địa lý Geofence (chống bay nhầm lộ trình cũ ở sân khác!)
        float worstVal = 0.0f;
        const float maxFenceM = (PM_MIS_FENCE_M >= 20.0f) ? PM_MIS_FENCE_M : 300.0f;
        const float maxAltM   = (PM_MIS_MAX_ALT_M >= 5.0f) ? PM_MIS_MAX_ALT_M : 120.0f;

        FenceCheckResult fenceRes = MissionGuard::checkGeofence(
            activeWps, activeCount, posHold.isHomeSet(), maxFenceM, maxAltM,
            [](double lat, double lon, float &n, float &e) { posHold.getLocalPosition(lat, lon, n, e); },
            worstVal
        );

        if (fenceRes != FenceCheckResult::FENCE_OK) {
            static uint32_t lastFenceWarnMs = 0;
            if (millis() - lastFenceWarnMs >= 3000) {
                lastFenceWarnMs = millis();
                if (fenceRes == FenceCheckResult::ERR_NO_HOME) {
                    espNetwork.sendGCSMessage(2, "TU CHOI AUTO: Chua chot Home GPS hop le!");
                } else if (fenceRes == FenceCheckResult::ERR_DIST_EXCEEDED) {
                    espNetwork.sendGCSMessage(2, "TU CHOI AUTO: WP cach Home %.0fm (>%.0fm)!", worstVal, maxFenceM);
                } else if (fenceRes == FenceCheckResult::ERR_ALT_EXCEEDED) {
                    espNetwork.sendGCSMessage(2, "TU CHOI AUTO: Do cao WP %.1fm vuot tran!", worstVal);
                } else {
                    espNetwork.sendGCSMessage(2, "TU CHOI AUTO: Toa do WP bang 0 khong hop le!");
                }
            }
            return;
        }

        // Chốt cứng ngân hàng bay (Latch Flight Slot) suốt cả hành trình (Lock-Free 100%)
        if (missionManager.latchFlightSlot() == 0) {
            return;
        }
        _currentWpIndex = 0;

        // Khóa mỏ neo Home cố định tại vị trí hiện tại
        _targetNorth_m = _curNorth_m;
        _targetEast_m  = _curEast_m;
        _targetAlt_m   = missionManager.getFlightItem(0).alt_m;
        posHold.lockAtCoordinates(_targetNorth_m, _targetEast_m);

        DEBUG_PRINTF("[AutoMission] Cong an toan + Geofence Pass! Bat dau TAKEOFF len %.2fm.\n", _targetAlt_m);
        _currentState = MissionState::TAKEOFF;
    }
}

// CASE 1: TAKEOFF
void ModeAutoMission::handleState_Takeoff(float dt) {
    (void)dt;
    // Bảo vệ thoát mặt đất chuẩn ArduPilot: dưới 0.25m giữ thân phẳng 0 độ, vượt 0.25m mới đóng khóa PosHold
    if (!_hasClearedGround && _curAlt_m >= 0.25f) {
        _hasClearedGround = true;
    }

    posHold.lockAtCoordinates(_targetNorth_m, _targetEast_m);
    _targetYawRate_dps = 0.0f;

    if (_guard.isTakeoffComplete(_curAlt_m, _targetAlt_m, _curVz_mps)) {
        DEBUG_PRINTLN("[AutoMission] Takeoff hoan tat!");

        const MissionWaypoint &wpTakeoff = missionManager.getFlightItem(_currentWpIndex);

        if (_currentWpIndex == 0 &&
            wpTakeoff.action != (uint8_t)WaypointAction::ACTION_TAKEOFF &&
            (wpTakeoff.lat_e7 != 0 || wpTakeoff.lon_e7 != 0)) {
            float wp0N = 0.0f, wp0E = 0.0f;
            posHold.getLocalPosition((double)wpTakeoff.lat_e7 * 1e-7, (double)wpTakeoff.lon_e7 * 1e-7, wp0N, wp0E);
            if (MissionMath::getDistance2D(_curNorth_m, _curEast_m, wp0N, wp0E) > 1.5f) {
                _targetNorth_m        = wp0N;
                _targetEast_m         = wp0E;
                _targetAlt_m          = wpTakeoff.alt_m;
                _targetHeadingDeg     = MissionMath::getBearingDeg(_curNorth_m, _curEast_m, wp0N, wp0E);
                posHold.lockAtCoordinates(_curNorth_m, _curEast_m);
                _alignStartTime_ms    = millis();
                _wpSettleStartTime_ms = 0;
                _currentState         = MissionState::ALIGN_HEADING;
                return;
            }
        }

        if (wpTakeoff.stayTime_s > 0.05f) {
            DEBUG_PRINTF("[AutoMission] Dung cho tai Home sau Takeoff trong %.1fs...\n", wpTakeoff.stayTime_s);
            _holdStartTime_ms = millis();
            _currentState     = MissionState::HOLD_AT_WP;
        } else {
            advanceToNextWaypoint();
        }
    }
}

// CASE 2: ALIGN_HEADING
void ModeAutoMission::handleState_AlignHeading() {
    uint32_t now_ms = millis();
    if (_alignStartTime_ms == 0) {
        _alignStartTime_ms = now_ms;
    }

    _targetYawRate_dps = MissionMath::calculateTargetYawRate(_targetHeadingDeg, _currentYawDeg);

    bool aligned  = _guard.isHeadingAligned(_currentYawDeg, _targetHeadingDeg);
    bool timedOut = ((now_ms - _alignStartTime_ms) >= 6000);

    if (aligned || timedOut) {
        _targetYawRate_dps    = 0.0f;
        _alignStartTime_ms    = 0;
        _wpSettleStartTime_ms = 0;

        const uint8_t flightTotal = missionManager.getFlightCount();
        if (_currentWpIndex >= flightTotal) {
            DEBUG_PRINTF("[AutoMission] %s ve Home -> Chuyen sang RETURN_HOME!\n",
                         aligned ? "Da dong chinh mui" : "Het 6s xoay mui");
            _currentState = MissionState::RETURN_HOME;
        } else {
            const MissionWaypoint &wp = missionManager.getFlightItem(_currentWpIndex);
            if (wp.action == (uint8_t)WaypointAction::ACTION_RETURN_HOME) {
                DEBUG_PRINTF("[AutoMission] %s ve Home -> Chuyen sang RETURN_HOME!\n",
                             aligned ? "Da dong chinh mui" : "Het 6s xoay mui");
                _currentState = MissionState::RETURN_HOME;
            } else {
                DEBUG_PRINTF("[AutoMission] %s -> Chuyen sang FLY_TO_WP!\n",
                             aligned ? "Da dong chinh mui xong" : "Het 6s xoay mui");
                _currentState = MissionState::FLY_TO_WP;
            }
        }
    }
}

// CASE 3: FLY_TO_WP
void ModeAutoMission::handleState_FlyToWp(float dt) {
    (void)dt;
    const MissionWaypoint &wp = missionManager.getFlightItem(_currentWpIndex);

    double targetLat = (double)wp.lat_e7 * 1e-7;
    double targetLon = (double)wp.lon_e7 * 1e-7;
    posHold.getLocalPosition(targetLat, targetLon, _targetNorth_m, _targetEast_m);
    _targetAlt_m = wp.alt_m;
    posHold.lockAtCoordinates(_targetNorth_m, _targetEast_m);

    float dist2D = MissionMath::getDistance2D(_curNorth_m, _curEast_m, _targetNorth_m, _targetEast_m);

    if (dist2D <= 1.5f) {
        _targetYawRate_dps = 0.0f;
    } else {
        _targetYawRate_dps = MissionMath::calculateTargetYawRate(_targetHeadingDeg, _currentYawDeg);
    }

    // Chỉ bắt buộc phanh hãm tốc độ đối với điểm cần dừng hẳn (HOLD / LAND / RTL / delay > 0)
    // Điểm WAYPOINT không cài chờ (stayTime_s <= 0.05s) chỉ kiểm tra bán kính để tránh bẫy lệch pha
    bool requireStop = (wp.action == (uint8_t)WaypointAction::ACTION_HOLD ||
                        wp.action == (uint8_t)WaypointAction::ACTION_LAND ||
                        wp.action == (uint8_t)WaypointAction::ACTION_RETURN_HOME ||
                        wp.stayTime_s > 0.05f);

    bool reached = requireStop
        ? _guard.isPrecisionStopReached(dist2D, _groundSpeed_mps, wp.acceptanceRadius_m,
                                        _wpSettleStartTime_ms, millis())
        : _guard.isFlyThroughReached(dist2D, wp.acceptanceRadius_m);

    if (reached) {
        _targetYawRate_dps    = 0.0f;
        _wpSettleStartTime_ms = 0;
        DEBUG_PRINTF("[AutoMission] Da den WP #%u (dist=%.2fm, speed=%.2fm/s, stop=%u)!\n",
                     _currentWpIndex, dist2D, _groundSpeed_mps, (unsigned)requireStop);

        if (wp.action == (uint8_t)WaypointAction::ACTION_HOLD) {
            _holdStartTime_ms = millis();
            _currentState     = MissionState::HOLD_AT_WP;
        } else if (wp.action == (uint8_t)WaypointAction::ACTION_WAYPOINT ||
                   wp.action == (uint8_t)WaypointAction::ACTION_TAKEOFF) {
            if (wp.stayTime_s > 0.05f) {
                _holdStartTime_ms = millis();
                _currentState     = MissionState::HOLD_AT_WP;
            } else {
                advanceToNextWaypoint();
            }
        } else if (wp.action == (uint8_t)WaypointAction::ACTION_RETURN_HOME) {
            _currentState = MissionState::RETURN_HOME;
        } else if (wp.action == (uint8_t)WaypointAction::ACTION_LAND) {
            _touchdownStartTime_ms = 0;
            _currentState          = MissionState::LANDING;
        }
    }
}

// CASE 4: HOLD_AT_WP
void ModeAutoMission::handleState_HoldAtWp() {
    posHold.lockAtCoordinates(_targetNorth_m, _targetEast_m);
    _targetYawRate_dps = 0.0f;

    uint32_t holdDuration_ms = (uint32_t)(missionManager.getFlightItem(_currentWpIndex).stayTime_s * 1000.0f);
    if ((millis() - _holdStartTime_ms) >= holdDuration_ms) {
        DEBUG_PRINTF("[AutoMission] Da het thoi gian dung %lums tai WP #%u.\n",
                     (unsigned long)holdDuration_ms, _currentWpIndex);
        advanceToNextWaypoint();
    }
}

// CASE 5: RETURN_HOME
void ModeAutoMission::handleState_ReturnHome(float dt) {
    (void)dt;
    _targetNorth_m = 0.0f;
    _targetEast_m  = 0.0f;
    posHold.lockAtCoordinates(0.0f, 0.0f);

    float distHome = MissionMath::getDistance2D(_curNorth_m, _curEast_m, 0.0f, 0.0f);

    if (distHome <= 1.5f) {
        _targetYawRate_dps = 0.0f;
    } else {
        _targetYawRate_dps = MissionMath::calculateTargetYawRate(_targetHeadingDeg, _currentYawDeg);
    }

    if (_guard.isPrecisionStopReached(distHome, _groundSpeed_mps, 1.5f,
                                      _wpSettleStartTime_ms, millis())) {
        DEBUG_PRINTLN("[AutoMission] Da ve toi Home (0, 0) -> Chuyen sang LANDING!");
        _touchdownStartTime_ms = 0;
        _wpSettleStartTime_ms  = 0;
        _currentState          = MissionState::LANDING;
    }
}

// CASE 6: LANDING
void ModeAutoMission::handleState_Landing(float dt) {
    (void)dt;
    posHold.lockAtCoordinates(_targetNorth_m, _targetEast_m);

    _targetVz_mps      = -0.30f;
    _targetYawRate_dps = 0.0f;

    if (_guard.checkLandingComplete(_curAlt_m, _curVz_mps, _touchdownStartTime_ms, millis())) {
        DEBUG_PRINTLN("[AutoMission] Cham dat kep 400ms thanh cong -> LANDED!");
        _currentState   = MissionState::LANDED;
        _isLandedLocked = true;
    }
}

// CASE 7: LANDED
void ModeAutoMission::handleState_Landed() {
    _targetVz_mps      = 0.0f;
    _targetYawRate_dps = 0.0f;

    altHold.resetController();
    fc.syncYawTarget(_currentYawDeg, true);

    if (isSystemArmed) {
        isSystemArmed        = false;
        state.isArmed        = false;
        requireArmSwitchLow  = true;
        pendingPidSave       = true;
        _isFailsafeRtlActive = false;
        DEBUG_PRINTLN("[AutoMission] LANDED: Da tu dong khoa dong co (Auto-Disarm) an toan!");
        espNetwork.sendGCSMessage(0, "AUTO MISSION: Da ha canh & tu khoa dong co!");
    }
}

// =============================================================================
// VÒNG LẶP ĐIỀU KHIỂN CHÍNH 500Hz
// =============================================================================
void ModeAutoMission::run(const RCData& rcData, float roll_est, float pitch_est,
                          float gyroX, float gyroY, float gyroZ, float dt) {
    _curNorth_m      = kalman2D_PosX.getPosition();
    _curEast_m       = kalman2D_PosY.getPosition();
    _curVn_mps       = kalman2D_PosX.getVelocity();
    _curVe_mps       = kalman2D_PosY.getVelocity();
    _curAlt_m        = altHold.getEstimatedAltitude();
    _curVz_mps       = altHold.getEstimatedVelocity();
    _currentYawDeg   = currentYaw;
    _groundSpeed_mps = MissionMath::getGroundSpeed(_curVn_mps, _curVe_mps);
    _isKalmanHealthy = (kalman2D_PosX.isHealthy() && kalman2D_PosY.isHealthy());

    SystemData sys;
    bool isGpsFresh = false;
    if (sensorManager.readData(sys)) {
        isGpsFresh = posHold.isHomeSet() &&
                     (sys.gpsNumSV >= POSHOLD_MIN_SATS) &&
                     (sys.gpsFixMode >= POSHOLD_MIN_FIX) &&
                     ((millis() - sys.gpsTimestamp) < 1500);
    }
    bool isNavHealthyNow = _isKalmanHealthy && isGpsFresh;

    static uint32_t navBadStartMs = 0;
    bool isAirborneNavState = (_currentState != MissionState::STANDBY &&
                               _currentState != MissionState::LANDING &&
                               _currentState != MissionState::LANDED);
    if (isAirborneNavState) {
        if (!isNavHealthyNow) {
            if (navBadStartMs == 0) {
                navBadStartMs = millis();
            } else if ((millis() - navBadStartMs) >= 1000) {
                _touchdownStartTime_ms = 0;
                _currentState          = MissionState::LANDING;
                navBadStartMs          = 0;
                DEBUG_PRINTLN("[AutoMission] FAILSAFE GPS: Mat tin hieu dinh vi > 1s -> Chuyen sang LANDING tai cho!");
                espNetwork.sendGCSMessage(2, "AUTO CANH BAO: Mat GPS > 1s -> Tu ha canh tai cho!");
            }
        } else {
            navBadStartMs = 0;
        }
    } else {
        navBadStartMs = 0;
    }

    float deltaN = 0.0f, deltaE = 0.0f;
    kalman2D_PosX.consumeJump(deltaN);
    kalman2D_PosY.consumeJump(deltaE);

    switch (_currentState) {
        case MissionState::STANDBY:       handleState_Standby();        break;
        case MissionState::TAKEOFF:       handleState_Takeoff(dt);      break;
        case MissionState::ALIGN_HEADING: handleState_AlignHeading();   break;
        case MissionState::FLY_TO_WP:     handleState_FlyToWp(dt);      break;
        case MissionState::HOLD_AT_WP:    handleState_HoldAtWp();       break;
        case MissionState::RETURN_HOME:   handleState_ReturnHome(dt);   break;
        case MissionState::LANDING:       handleState_Landing(dt);      break;
        case MissionState::LANDED:        handleState_Landed();         break;
    }

    // [P0 SAFETY]: Chỉ được trả MOTOR_IDLE_SPEED (1090us) khi ĐÃ HẠ CÁNH hoặc thực sự còn ở mặt đất.
    // Tuyệt đối cấm cắt ga giữa trời nếu vô tình gạt Ch8 vào AUTO khi STANDBY không đạt điều kiện!
    const bool isAirborne = (_curAlt_m >= 0.35f) || (rcData.throttle >= 1150.0f);
    if (_currentState == MissionState::LANDED || (_currentState == MissionState::STANDBY && !isAirborne)) {
        fc.update(0.0f, 0.0f, 0.0f,
                  roll_est, pitch_est, _currentYawDeg,
                  gyroX, gyroY, gyroZ, dt,
                  MOTOR_IDLE_SPEED, false, true);
        return;
    }

    if (_currentState == MissionState::STANDBY && isAirborne) {
        static uint32_t lastStandbyAirWarnMs = 0;
        if (millis() - lastStandbyAirWarnMs >= 2000) {
            lastStandbyAirWarnMs = millis();
            espNetwork.sendGCSMessage(2, "AUTO TU CHOI TREN KHONG: Giu bay du phong!");
        }
        if (_targetAlt_m < 0.35f) {
            _targetAlt_m = fmaxf(_curAlt_m, 0.5f);
        }
        if (isNavHealthyNow && !posHold.isPositionLocked()) {
            _targetNorth_m = _curNorth_m;
            _targetEast_m  = _curEast_m;
            posHold.lockAtCoordinates(_targetNorth_m, _targetEast_m);
        }
    }

    // Cho phép tốc độ leo hồi phục 1.0 m/s xuyên suốt cả TAKEOFF lẫn bay hành trình (thắng lực đè của gió);
    // chiều hạ độ cao vẫn kẹp êm -0.50 m/s
    if (_currentState != MissionState::LANDING) {
        float altError = _targetAlt_m - _curAlt_m;
        _targetVz_mps  = altHold.sqrtController(altError, PID_ALT_POS_P, 1.0f);
        _targetVz_mps  = constrain(_targetVz_mps, -0.50f, 1.0f);
    }

    float autoThrottle = altHold.updateZController(_targetVz_mps, dt, roll_est, pitch_est);

    // Bảo vệ thoát mặt đất: khi TAKEOFF dưới 0.25m giữ thân phẳng 0 độ, vượt 0.25m mới bật PosHold
    float gpsRollDeg  = 0.0f;
    float gpsPitchDeg = 0.0f;
    bool allowPosHold = isNavHealthyNow && (_currentState != MissionState::TAKEOFF || _hasClearedGround);
    posHold.update(_curNorth_m, _curEast_m,
                   _curVn_mps, _curVe_mps,
                   _currentYawDeg, dt,
                   gpsRollDeg, gpsPitchDeg,
                   allowPosHold);

    float finalRollTarget  = constrain(rcData.roll  + gpsRollDeg,  -MAX_LEAN_ANGLE_POSHOLD, MAX_LEAN_ANGLE_POSHOLD);
    float finalPitchTarget = constrain(rcData.pitch + gpsPitchDeg, -MAX_LEAN_ANGLE_POSHOLD, MAX_LEAN_ANGLE_POSHOLD);

    float finalYawRateTarget = _targetYawRate_dps;
    if (fabsf(rcData.yaw) > 5.0f) {
        finalYawRateTarget = rcData.yaw;
    }

    fc.update(finalRollTarget, finalPitchTarget, finalYawRateTarget,
              roll_est, pitch_est, _currentYawDeg,
              gyroX, gyroY, gyroZ, dt,
              autoThrottle, false);
}
