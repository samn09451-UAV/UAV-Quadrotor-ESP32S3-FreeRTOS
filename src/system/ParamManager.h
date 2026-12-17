#ifndef PARAM_MANAGER_H
#define PARAM_MANAGER_H

#include <Arduino.h>
#include <Preferences.h>

// =============================================================================
// ParamManager — Quản lý tập trung toàn bộ tham số tuning hệ thống
// Thay thế các #define cố định trong Config.h bằng biến runtime lưu Flash NVS.
// =============================================================================

// ── BỘ LỌC EKF THÁI ĐỘ (Roll / Pitch) ────────────────────────────────────
extern float PM_EKF_GYRO_NOISE;    // sigma nhiễu Gyro (deg/s)
extern float PM_EKF_ACCEL_NOISE;   // sigma nhiễu Accel (deg)
extern float PM_EKF_BIAS_NOISE;    // tốc độ trôi Gyro bias (deg/s/√s)

// ── BỘ LỌC KALMAN ĐỘ CAO Z ────────────────────────────────────────────────
extern float PM_Z_ACCEL_NOISE;     // phương sai nhiễu gia tốc Z (m/s²)
extern float PM_Z_BARO_NOISE;      // phương sai nhiễu áp kế BMP388 (m)

// ── BỘ LỌC KALMAN VỊ TRÍ XY / GPS ────────────────────────────────────────
extern float PM_XY_ACCEL_NOISE;    // phương sai nhiễu gia tốc ngang (m/s²)
extern float PM_XY_GPS_POS_NOISE;  // phương sai nhiễu vị trí GPS (m)
extern float PM_XY_GPS_VEL_NOISE;  // phương sai nhiễu vận tốc Doppler GPS (m/s)
extern float PM_XY_GPS_GATE_M;     // ngưỡng cổng lọc gai GPS (m)

// ── COMPASS & YAW ─────────────────────────────────────────────────────────
extern float PM_MAG_DECLINATION;   // độ lệch từ thiên (deg)
extern float PM_YAW_MAG_NOISE;     // sigma nhiễu la bàn (deg)

// ── ĐỘNG LỰC HỌC & MOTOR ──────────────────────────────────────────────────
extern float PM_MAX_VERT_SPEED;    // vận tốc leo/hạ tối đa AltHold (m/s)
extern float PM_HOVER_THROTTLE;    // điểm ga lơ lửng (us)
extern float PM_MAX_THROTTLE;      // ga tối đa (us)
extern float PM_MOTOR_MIN_PWM;     // PWM motor tối thiểu khi armed (us)
extern float PM_MOTOR_MAX_PWM;     // PWM motor tối đa (us)

// ── AN TOÀN AUTO MISSION (GEOFENCE) ───────────────────────────────────────
extern float PM_MIS_FENCE_M;       // bán kính hàng rào địa lý tối đa từ Home (m)
extern float PM_MIS_MAX_ALT_M;     // trần độ cao tối đa cho phép của Waypoint (m)

// ── CỜ YÊU CẦU ÁP DỤNG TRÊN CORE 1 & GHI FLASH KHI DISARM ──
extern volatile bool pendingParamApply;
extern volatile bool pendingParamSave;

// =============================================================================
// API
// =============================================================================

// Nạp tất cả tham số từ Flash NVS (gọi trong setup() sau loadPID())
void loadParams();

// Lưu tất cả tham số vào Flash NVS (gọi trong Task_Telemetry khi pendingParamSave=true)
void saveParams();

// Áp dụng tham số vừa cập nhật vào các đối tượng bộ lọc đang chạy
// (gọi ngay sau khi nhận SET_PARAM từ GCS)
void applyParams();

// Gọi khi nhận ParamSetPacket từ GCS: cập nhật biến và đặt cờ lưu + áp dụng
// Trả về true nếu tên tham số hợp lệ
bool setParamByName(const char* name, float value);

// Trả về số lượng tham số trong bảng
uint8_t getParamCount();

// Lấy tham số theo chỉ số (dùng để gửi toàn bộ lên GCS khi nhận PARAM_REQUEST)
// name_out: buffer ít nhất 20 ký tự, value_out: giá trị tương ứng
// Trả về false nếu index vượt quá số lượng
bool getParamByIndex(uint8_t index, char* name_out, float* value_out);

#endif // PARAM_MANAGER_H
