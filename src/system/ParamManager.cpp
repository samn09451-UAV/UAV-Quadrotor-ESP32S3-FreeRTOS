#include "ParamManager.h"
#include "FlightTasks.h"   // extern ekf, kalman2D_PosX/Y, altHold
#include "../config/Config.h"  // MAG_DECLINATION_DEG, HOVER_THROTTLE, ...

// =============================================================================
// ĐỊNH NGHĨA GIÁ TRỊ MẶC ĐỊNH & BIẾN TOÀN CỤC
// Các giá trị default khớp với #define trong Config.h
// =============================================================================

// BỘ LỌC EKF
float PM_EKF_GYRO_NOISE    = 0.5f;
float PM_EKF_ACCEL_NOISE   = 0.1f;
float PM_EKF_BIAS_NOISE    = 0.003f;

// KALMAN ĐỘ CAO Z (Khớp 100% giá trị đã bay thực tế trong Config.h)
float PM_Z_ACCEL_NOISE     = Q_ACCEL_Z_NOISE;
float PM_Z_BARO_NOISE      = R_BARO_NOISE;

// KALMAN VỊ TRÍ XY
float PM_XY_ACCEL_NOISE    = 0.50f;
float PM_XY_GPS_POS_NOISE  = 4.00f;
float PM_XY_GPS_VEL_NOISE  = 0.50f;
float PM_XY_GPS_GATE_M     = 5.0f;

// COMPASS & YAW
float PM_MAG_DECLINATION   = -1.7f;
float PM_YAW_MAG_NOISE     = 2.0f;

// DYNAMICS
float PM_MAX_VERT_SPEED    = 2.0f;
float PM_HOVER_THROTTLE    = 1450.0f;
float PM_MAX_THROTTLE      = 2000.0f;
float PM_MOTOR_MIN_PWM     = 1100.0f;
float PM_MOTOR_MAX_PWM     = 1800.0f;

// AUTO MISSION GEOFENCE
float PM_MIS_FENCE_M       = 300.0f;
float PM_MIS_MAX_ALT_M     = 120.0f;

// Cờ yêu cầu áp dụng vào bộ lọc trên Core 1 & lưu Flash khi Disarm
volatile bool pendingParamApply = false;
volatile bool pendingParamSave  = false;
static volatile bool _pendingHoverOverride = false;

// =============================================================================
// BẢNG TRA CỨU THAM SỐ — Mỗi phần tử gồm tên GCS, khóa NVS (<=15 ký tự), khóa cũ (nếu có) & con trỏ
// =============================================================================
struct ParamEntry {
    const char* name;
    const char* nvsKey;
    const char* legacyKey;
    float*      ptr;
};

static const ParamEntry PARAM_TABLE[] = {
    // EKF
    { "EKF_GYRO_NOISE",   "EKF_GYRO_NOISE",  nullptr,           &PM_EKF_GYRO_NOISE   },
    { "EKF_ACCEL_NOISE",  "EKF_ACCEL_NOISE", nullptr,           &PM_EKF_ACCEL_NOISE  },
    { "EKF_BIAS_NOISE",   "EKF_BIAS_NOISE",  nullptr,           &PM_EKF_BIAS_NOISE   },
    // Kalman Z
    { "Z_ACCEL_NOISE",    "Z_ACCEL_NOISE",   nullptr,           &PM_Z_ACCEL_NOISE    },
    { "Z_BARO_NOISE",     "Z_BARO_NOISE",    nullptr,           &PM_Z_BARO_NOISE     },
    // Kalman XY (khóa NVS <= 15 ký tự, tự di chuyển dữ liệu từ khóa cắt 15 ký tự cũ)
    { "XY_ACCEL_NOISE",   "XY_ACCEL_NOISE",  nullptr,           &PM_XY_ACCEL_NOISE   },
    { "XY_GPS_POS_NOISE", "xy_gps_pos_n",    "XY_GPS_POS_NOIS", &PM_XY_GPS_POS_NOISE },
    { "XY_GPS_VEL_NOISE", "xy_gps_vel_n",    "XY_GPS_VEL_NOIS", &PM_XY_GPS_VEL_NOISE },
    { "XY_GPS_GATE_M",    "XY_GPS_GATE_M",   nullptr,           &PM_XY_GPS_GATE_M    },
    // Compass & Yaw
    { "MAG_DECLINATION",  "MAG_DECLINATION", nullptr,           &PM_MAG_DECLINATION  },
    { "YAW_MAG_NOISE",    "YAW_MAG_NOISE",   nullptr,           &PM_YAW_MAG_NOISE    },
    // Dynamics
    { "MAX_VERT_SPEED",   "MAX_VERT_SPEED",  nullptr,           &PM_MAX_VERT_SPEED   },
    { "HOVER_THROTTLE",   "HOVER_THROTTLE",  nullptr,           &PM_HOVER_THROTTLE   },
    { "MAX_THROTTLE",     "MAX_THROTTLE",    nullptr,           &PM_MAX_THROTTLE     },
    { "MOTOR_MIN_PWM",    "MOTOR_MIN_PWM",   nullptr,           &PM_MOTOR_MIN_PWM    },
    { "MOTOR_MAX_PWM",    "MOTOR_MAX_PWM",   nullptr,           &PM_MOTOR_MAX_PWM    },
    // Auto Mission Geofence
    { "MIS_FENCE_M",      "MIS_FENCE_M",     nullptr,           &PM_MIS_FENCE_M      },
    { "MIS_MAX_ALT_M",    "MIS_MAX_ALT_M",   nullptr,           &PM_MIS_MAX_ALT_M    },
};

static const uint8_t PARAM_COUNT = sizeof(PARAM_TABLE) / sizeof(PARAM_TABLE[0]);

// =============================================================================
// TRIỂN KHAI API
// =============================================================================

uint8_t getParamCount() {
    return PARAM_COUNT;
}

// ── loadParams ───────────────────────────────────────────────────────────────
void loadParams() {
    Preferences prefs;
    prefs.begin("params", true); // read-only

    for (uint8_t i = 0; i < PARAM_COUNT; i++) {
        const ParamEntry& e = PARAM_TABLE[i];
        if (prefs.isKey(e.nvsKey)) {
            *(e.ptr) = prefs.getFloat(e.nvsKey, *(e.ptr));
        } else if (e.legacyKey != nullptr && prefs.isKey(e.legacyKey)) {
            // Đọc chuyển tiếp từ khóa 15 ký tự cũ để không mất bộ số đã lưu trước đây
            *(e.ptr) = prefs.getFloat(e.legacyKey, *(e.ptr));
        }
    }
    prefs.end();

    // Chỉ cho phép ghi đè hover_throttle lúc boot (hoặc khi GCS gửi đích danh HOVER_THROTTLE)
    _pendingHoverOverride = true;
    applyParams();
    Serial.println("[ParamManager] Da nap tham so tu Flash NVS thanh cong.");
}

// ── saveParams ───────────────────────────────────────────────────────────────
void saveParams() {
    // Đồng bộ lại HOVER_THROTTLE thực tế đang học trước khi ghi Flash
    PM_HOVER_THROTTLE = altHold.getHoverThrottle();

    Preferences prefs;
    prefs.begin("params", false); // read-write

    for (uint8_t i = 0; i < PARAM_COUNT; i++) {
        prefs.putFloat(PARAM_TABLE[i].nvsKey, *(PARAM_TABLE[i].ptr));
    }
    prefs.end();
    Serial.println("[ParamManager] Da luu tham so vao Flash NVS.");
}

// ── applyParams ──────────────────────────────────────────────────────────────
// Áp dụng giá trị tham số vào các đối tượng bộ lọc đang chạy trong RAM.
// Gọi sau loadParams() và sau mỗi lần nhận SET_PARAM từ GCS.
void applyParams() {
    // 1. EKF Attitude (6-State Error-State EKF)
    // Quy đổi PM_YAW_MAG_NOISE (độ) sang sigma (rad); tham số thứ 4 (magBiasWalk) không dùng -> truyền 0.0f
    float magNormNoise = PM_YAW_MAG_NOISE * 0.0174532925f;
    ekf.setNoiseParams(PM_EKF_GYRO_NOISE, PM_EKF_ACCEL_NOISE, PM_EKF_BIAS_NOISE,
                       0.0f, magNormNoise);

    // 2. Kalman 2D Độ cao Z — Cập nhật trực tiếp vào đối tượng altHold đang chạy
    altHold.setKalmanQR(PM_Z_ACCEL_NOISE, PM_Z_BARO_NOISE);

    // 3. Kalman 2D Vị trí XY — Kalman2D_Position có setQ() / setR() / setInnovationGate()
    kalman2D_PosX.setQ(PM_XY_ACCEL_NOISE);
    kalman2D_PosX.setR(PM_XY_GPS_POS_NOISE, PM_XY_GPS_VEL_NOISE);
    kalman2D_PosX.setInnovationGate(PM_XY_GPS_GATE_M);

    kalman2D_PosY.setQ(PM_XY_ACCEL_NOISE);
    kalman2D_PosY.setR(PM_XY_GPS_POS_NOISE, PM_XY_GPS_VEL_NOISE);
    kalman2D_PosY.setInnovationGate(PM_XY_GPS_GATE_M);

    // 4. AltHold hover throttle: chỉ ghi đè khi boot hoặc GCS gửi đích danh HOVER_THROTTLE,
    //    tránh việc SET_PARAM khác trên không xóa mất mức ga đã học
    if (_pendingHoverOverride && PM_HOVER_THROTTLE > 1000.0f && PM_HOVER_THROTTLE < 2000.0f) {
        altHold.setHoverThrottle(PM_HOVER_THROTTLE);
        _pendingHoverOverride = false;
    } else {
        PM_HOVER_THROTTLE = altHold.getHoverThrottle();
    }
}

// ── setParamByName ────────────────────────────────────────────────────────────
bool setParamByName(const char* name, float value) {
    for (uint8_t i = 0; i < PARAM_COUNT; i++) {
        if (strcmp(PARAM_TABLE[i].name, name) == 0) {
            *(PARAM_TABLE[i].ptr) = value;
            if (strcmp(name, "HOVER_THROTTLE") == 0) {
                _pendingHoverOverride = true;
            }
            return true;
        }
    }
    return false; // Tên không tồn tại trong bảng
}

// ── getParamByIndex ───────────────────────────────────────────────────────────
bool getParamByIndex(uint8_t index, char* name_out, float* value_out) {
    if (index >= PARAM_COUNT) return false;
    strncpy(name_out, PARAM_TABLE[index].name, 19);
    name_out[19] = '\0';
    *value_out = *(PARAM_TABLE[index].ptr);
    return true;
}
