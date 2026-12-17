#include "PosHold.h"
#include <math.h>

PosHold posHold;

// Quy ước phần cứng: Pitch > 0 là Chúi mũi tiến về phía trước (Nose Down)
#ifndef POSHOLD_PITCH_NOSE_DOWN_POSITIVE
#define POSHOLD_PITCH_NOSE_DOWN_POSITIVE 1
#endif

namespace {
constexpr float GRAVITY_MS2 = 9.80665f;
constexpr float DEG_TO_RAD_F = 0.017453292519943295f;
constexpr float MIN_DT = 0.0001f;
constexpr float MAX_DT = 0.1f;
} // namespace

PosHold::PosHold() { reset(); }

void PosHold::reset() {
  core.reset();
  guard.reset();

  target_posNorth_m = 0.0f;
  target_posEast_m = 0.0f;
  is_position_locked = false;
  currentState = PosHoldState::DEGRADED;
  relock_count = 0;

  current_pos_error_2d_m = 0.0f;
  output_target_roll_deg = 0.0f;
  output_target_pitch_deg = 0.0f;

  dbg = PosHoldDebug();
  dbg.state = currentState;
}

void PosHold::setHome(double lat, double lon) {
  guard.setHomeGPS(lat, lon);
  DEBUG_PRINTF("[PosHold] Da chot Home GPS: Lat=%.7f, Lon=%.7f\n", lat, lon);
}

void PosHold::resetHome() { guard.resetHome(); }

void PosHold::getLocalPosition(double lat, double lon, float &outNorth_m,
                               float &outEast_m) const {
  guard.gpsToLocalMeters(lat, lon, outNorth_m, outEast_m);
}

void PosHold::getLatLonFromLocal(float inNorth_m, float inEast_m,
                                 double &outLat, double &outLon) const {
  guard.localMetersToGps(inNorth_m, inEast_m, outLat, outLon);
}

void PosHold::lockAtCoordinates(float north_m, float east_m) {
  target_posNorth_m = north_m;
  target_posEast_m = east_m;
  is_position_locked = true;
}

// =============================================================================
// VÒNG LẶP ĐIỀU PHỐI CHÍNH 500Hz — LOGIC JOOP BROKKING (MỎ NEO CỐ ĐỊNH)
// =============================================================================
// Output: Góc sửa sai GPS (±MAX_LEAN_ANGLE_POSHOLD), KHÔNG bao gồm góc cần lái.
// Phép trộn góc phi công + GPS được thực hiện bên ngoài (ModePosHold::run()).
// =============================================================================
void PosHold::update(float currentNorth_m, float currentEast_m,
                     float currentVelNorth_mps, float currentVelEast_mps,
                     float currentYawDeg, float dt,
                     float &outGpsRollDeg, float &outGpsPitchDeg,
                     bool isEstimatorHealthy,
                     bool freezeIntegral) {
  if (!(dt > MIN_DT && dt < MAX_DT)) {
    outGpsRollDeg = output_target_roll_deg;
    outGpsPitchDeg = output_target_pitch_deg;
    return;
  }

  // Giới hạn gia tốc hiệu dụng theo góc nghiêng tối đa riêng của GPS (MAX_GPS_LEAN_ANGLE = 10.0°)
  const float maxTiltAccel =
      GRAVITY_MS2 * tanf(MAX_GPS_LEAN_ANGLE * DEG_TO_RAD_F);
  const float maxEffectiveAccel =
      fmaxf(0.5f, fminf(MAX_ACCEL_XY, maxTiltAccel));

  // -------------------------------------------------------------------------
  // BƯỚC 1: KIỂM TRA ĐỘ TIN CẬY CẢM BIẾN (FAILSAFE)
  // -------------------------------------------------------------------------
  if (!isEstimatorHealthy) {
    currentState = PosHoldState::DEGRADED;
    is_position_locked = false;
    output_target_roll_deg = 0.0f;
    output_target_pitch_deg = 0.0f;
    outGpsRollDeg = 0.0f;
    outGpsPitchDeg = 0.0f;
    dbg.state = currentState;
    dbg.isMaxLeanReached = false;
    return;
  }

  // -------------------------------------------------------------------------
  // BƯỚC 2: TÍNH SAI SỐ VỊ TRÍ ĐẾN ĐIỂM NEO CỐ ĐỊNH (LUÔN LUÔN Ở HOLD)
  // -------------------------------------------------------------------------
  // ★ LOGIC JOOP BROKKING: Điểm neo KHÔNG BAO GIỜ thay đổi.
  //   Dù phi công gạt cần lái đẩy drone đi xa, target vẫn giữ nguyên.
  //   Khi buông cần, chỉ còn lại góc GPS → drone tự bay ngược về điểm neo.
  // -------------------------------------------------------------------------
  currentState = PosHoldState::HOLD;

  float errorNorth = target_posNorth_m - currentNorth_m;
  float errorEast = target_posEast_m - currentEast_m;
  float errorDist = sqrtf(errorNorth * errorNorth + errorEast * errorEast);

  // [GUARD]: Cầu chì khẩn cấp khi lệch > 50m (GPS nhảy bậy)
  if (guard.checkEmergencyRelockRequired(errorDist, tuning.maxPosError)) {
    lockAtCoordinates(currentNorth_m, currentEast_m);
    if (relock_count < 255)
      relock_count++;

    errorNorth = target_posNorth_m - currentNorth_m;
    errorEast = target_posEast_m - currentEast_m;
    errorDist = sqrtf(errorNorth * errorNorth + errorEast * errorEast);
  }
  current_pos_error_2d_m = errorDist;

  // -------------------------------------------------------------------------
  // BƯỚC 3: TÍNH VẬN TỐC MONG MUỐN TỪ SAI SỐ VỊ TRÍ (VÒNG 1 CASCADE)
  // -------------------------------------------------------------------------
  float desiredVelNorth_mps = 0.0f, desiredVelEast_mps = 0.0f;
  float dv_de = 0.0f;
  core.computeDesiredVelocity(errorNorth, errorEast, PID_POS_P,
                              maxEffectiveAccel, MAX_VEL_XY,
                              desiredVelNorth_mps, desiredVelEast_mps, dv_de);

  // -------------------------------------------------------------------------
  // BƯỚC 4: VÒNG LẶP PID VẬN TỐC (VÒNG 2 CASCADE)
  // -------------------------------------------------------------------------
  float velErrNorth = desiredVelNorth_mps - currentVelNorth_mps;
  float velErrEast = desiredVelEast_mps - currentVelEast_mps;

  // [GUARD]: Lọc thông thấp LPF 5Hz cho gia tốc phản hồi khâu D
  float filteredAccelNorth = 0.0f, filteredAccelEast = 0.0f;
  guard.updateDerivativeFilter(currentVelNorth_mps, currentVelEast_mps, dt,
                               tuning.dLpfHz, filteredAccelNorth,
                               filteredAccelEast);

  // [GUARD]: Kiểm tra cơ chế Clamping xem có cho phép tích phân khâu I
  // Đóng băng I khi phi công chủ động lái đè tay (freezeIntegral == true) để chống tràn tích phân
  bool allowI = !freezeIntegral &&
      guard.shouldAllowIntegral(velErrNorth, velErrEast, dbg.accelNorth_mps2,
                                dbg.accelEast_mps2, maxEffectiveAccel);

  float rawAccelNorth = 0.0f, rawAccelEast = 0.0f;
  float iTermNorth    = 0.0f, iTermEast    = 0.0f;

  // [CORE]: Tính toán gia tốc yêu cầu từ PID Vận tốc (P + I + D)
  core.computeDesiredAcceleration(
      velErrNorth, velErrEast,
      filteredAccelNorth, filteredAccelEast, PID_VEL_XY_P, PID_VEL_XY_I,
      PID_VEL_XY_D, dt, allowI, PID_VEL_XY_I_MAX, rawAccelNorth, rawAccelEast,
      iTermNorth, iTermEast);

  // Kẹp gia tốc tổng không vượt quá góc nghiêng tối đa
  float accelMag =
      sqrtf(rawAccelNorth * rawAccelNorth + rawAccelEast * rawAccelEast);
  bool isMaxLeanReached = (accelMag > maxEffectiveAccel);
  if (isMaxLeanReached && accelMag > 1e-6f) {
    float scale = maxEffectiveAccel / accelMag;
    rawAccelNorth *= scale;
    rawAccelEast *= scale;
  }

  // -------------------------------------------------------------------------
  // BƯỚC 5: QUY ĐỔI GIA TỐC → GÓC NGHIÊNG (VÒNG 3 CASCADE) + GIỚI HẠN GPS
  // -------------------------------------------------------------------------
  core.convertAccelerationToTilt(
      rawAccelNorth, rawAccelEast, currentYawDeg, MAX_GPS_LEAN_ANGLE,
      POSHOLD_PITCH_NOSE_DOWN_POSITIVE, output_target_roll_deg,
      output_target_pitch_deg);

  // Kẹp an toàn trong giới hạn MAX_GPS_LEAN_ANGLE (±10.0°)
  output_target_roll_deg = constrain(output_target_roll_deg,
                                     -MAX_GPS_LEAN_ANGLE, MAX_GPS_LEAN_ANGLE);
  output_target_pitch_deg = constrain(output_target_pitch_deg,
                                      -MAX_GPS_LEAN_ANGLE, MAX_GPS_LEAN_ANGLE);

  outGpsRollDeg = output_target_roll_deg;
  outGpsPitchDeg = output_target_pitch_deg;

  // Ghi dữ liệu Debug
  dbg.state = currentState;
  dbg.targetNorth_m = target_posNorth_m;
  dbg.targetEast_m = target_posEast_m;
  dbg.desiredVelNorth_mps = desiredVelNorth_mps;
  dbg.desiredVelEast_mps = desiredVelEast_mps;
  dbg.accelNorth_mps2 = rawAccelNorth;
  dbg.accelEast_mps2 = rawAccelEast;
  dbg.integralAccelNorth = iTermNorth;
  dbg.integralAccelEast = iTermEast;
  dbg.isMaxLeanReached = isMaxLeanReached;
}
