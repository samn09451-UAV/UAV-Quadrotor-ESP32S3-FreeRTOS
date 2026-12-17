#ifndef POS_HOLD_H
#define POS_HOLD_H

#include "../config/Config.h"
#include "../config/DebugUtils.h"
#include "PosHoldGuard.h"
#include "PositionControllerCore.h"
#include <Arduino.h>

// =============================================================================
//                   BỘ ĐIỀU PHỐI GIỮ VỊ TRÍ 2D (POSHOLD ORCHESTRATOR)
// =============================================================================
// KIẾN TRÚC JOOP BROKKING (MỎ NEO CỐ ĐỊNH + TRỘN GÓC TRỰC TIẾP):
//   - Điểm neo được chốt 1 lần duy nhất khi gạt công tắc PosHold.
//   - Điểm neo TUYỆT ĐỐI KHÔNG thay đổi dù phi công gạt cần lái.
//   - Bộ điều khiển luôn tính góc sửa sai GPS để kéo về điểm neo cố định.
//   - Góc lái phi công được CỘNG TRỰC TIẾP với góc GPS bên ngoài (ModePosHold).
// =============================================================================

// Giới hạn góc nghiêng tối đa riêng của vòng điều khiển GPS tự động (độ)
#define MAX_GPS_LEAN_ANGLE 10.0f

// Các trạng thái của máy trạng thái (FSM)
enum class PosHoldState : uint8_t {
  DEGRADED = 0, // Suy giảm: GPS/Kalman lỗi -> phi công lái góc thô
  HOLD     = 1  // Đang giữ vị trí tại điểm neo cố định
};

// Cấu hình tham số điều chỉnh
struct PosHoldTuning {
  float maxPosError = 50.0f; // Cầu chì khẩn cấp: lệch > 50m thì relock tại chỗ mới
  float dLpfHz = 5.0f;       // Lọc LPF cho khâu D (Hz)
  float iErrClip = 2.0f;     // Kẹp sai số nạp vào khâu I (m/s)
};

// Gói dữ liệu giám sát Debug
struct PosHoldDebug {
  PosHoldState state = PosHoldState::DEGRADED;
  float targetNorth_m = 0.0f;
  float targetEast_m = 0.0f;
  float desiredVelNorth_mps = 0.0f;
  float desiredVelEast_mps = 0.0f;
  float accelNorth_mps2 = 0.0f;
  float accelEast_mps2 = 0.0f;
  float integralAccelNorth = 0.0f;
  float integralAccelEast = 0.0f;
  bool isMaxLeanReached = false;
};

class PosHold {
private:
  // ---- ĐIỂM KHÓA VỊ TRÍ (MỎ NEO CỐ ĐỊNH) ----
  float target_posNorth_m = 0.0f; // Bắc — KHÔNG BAO GIỜ THAY ĐỔI sau khi chốt
  float target_posEast_m = 0.0f;  // Đông — KHÔNG BAO GIỜ THAY ĐỔI sau khi chốt
  bool is_position_locked = false;

  // ---- TRẠNG THÁI ----
  PosHoldState currentState = PosHoldState::DEGRADED;
  uint8_t relock_count = 0;

  // ---- DỮ LIỆU ĐẦU RA ----
  float current_pos_error_2d_m = 0.0f;
  float output_target_roll_deg = 0.0f;  // Góc sửa sai GPS (giới hạn ±MAX_GPS_LEAN_ANGLE)
  float output_target_pitch_deg = 0.0f;

public:
  // 2 Module thành phần tách biệt
  PositionControllerCore core;
  PosHoldGuard guard;

  PosHoldTuning tuning;
  PosHoldDebug dbg;

  PosHold();

  void reset();

  // Ủy quyền cho Guard quản lý mốc Home 
  void setHome(double lat, double lon);
  void resetHome();
  bool isHomeSet() const { return guard.isHomeSet(); }
  void getLocalPosition(double lat, double lon, float &outNorth_m,
                        float &outEast_m) const;
  void getLatLonFromLocal(float inNorth_m, float inEast_m, double &outLat,
                          double &outLon) const;

  // Quản lý khóa vị trí (mỏ neo cố định)
  void lockAtCoordinates(float north_m, float east_m);
  void unlockPosition() { is_position_locked = false; }
  bool isPositionLocked() const { return is_position_locked; }

  // =========================================================================
  // VÒNG LẶP ĐIỀU PHỐI CHÍNH 500Hz
  // Output: góc sửa sai GPS (±MAX_GPS_LEAN_ANGLE), KHÔNG bao gồm góc cần lái
  // =========================================================================
  void update(float currentNorth_m, float currentEast_m,
              float currentVelNorth_mps, float currentVelEast_mps,
              float currentYawDeg, float dt,
              float &outGpsRollDeg, float &outGpsPitchDeg,
              bool isEstimatorHealthy,
              bool freezeIntegral = false);

  PosHoldState getState() const { return currentState; }
  float getPositionError() const { return current_pos_error_2d_m; }
  float getTargetNorth_m() const { return target_posNorth_m; }
  float getTargetEast_m() const { return target_posEast_m; }
  uint8_t getRelockCount() const { return relock_count; }
};

extern PosHold posHold;

#endif // POS_HOLD_H
