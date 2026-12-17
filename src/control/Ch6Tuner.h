#ifndef CH6_TUNER_H
#define CH6_TUNER_H

#include <Arduino.h>
#include "../config/Config.h"

// =============================================================================
// BẢNG 24 THAM SỐ PID HỖ TRỢ TUNING THỜI GIAN THỰC QUA NÚM XOAY CH6 (ARDUPILOT STYLE)
// =============================================================================
enum TuneParamType : uint8_t {
    TUNE_NONE                     = 0,   // Tắt tuning (khóa núm xoay)

    // ── 1. VÒNG RATE (VẬN TỐC GÓC) ──────────────────────────────────────────
    TUNE_RATE_ROLL_P              = 1,   // KP_RATE_ROLL
    TUNE_RATE_ROLL_I              = 2,   // KI_RATE_ROLL
    TUNE_RATE_ROLL_D              = 3,   // KD_RATE_ROLL

    TUNE_RATE_PITCH_P             = 4,   // KP_RATE_PITCH
    TUNE_RATE_PITCH_I             = 5,   // KI_RATE_PITCH
    TUNE_RATE_PITCH_D             = 6,   // KD_RATE_PITCH

    // Tùy chọn chỉnh đồng thời Roll & Pitch (chuẩn ArduPilot Opt 4/5/21)
    TUNE_RATE_ROLL_PITCH_P        = 7,   // Đồng bộ cả Roll & Pitch Rate P
    TUNE_RATE_ROLL_PITCH_I        = 8,   // Đồng bộ cả Roll & Pitch Rate I
    TUNE_RATE_ROLL_PITCH_D        = 9,   // Đồng bộ cả Roll & Pitch Rate D

    TUNE_RATE_YAW_P               = 10,  // KP_RATE_YAW
    TUNE_RATE_YAW_I               = 11,  // KI_RATE_YAW
    TUNE_RATE_YAW_D               = 12,  // KD_RATE_YAW

    // ── 2. VÒNG ANGLE (GÓC NGHIÊNG THÁI ĐỘ) ─────────────────────────────────
    TUNE_ANGLE_ROLL_P             = 13,  // KP_ANGLE_ROLL
    TUNE_ANGLE_PITCH_P            = 14,  // KP_ANGLE_PITCH
    TUNE_ANGLE_ROLL_PITCH_P       = 15,  // Đồng bộ cả Roll & Pitch Angle P
    TUNE_ANGLE_YAW_P              = 16,  // KP_ANGLE_YAW (Khóa hướng mũi)

    // ── 3. VÒNG ALTITUDE HOLD (ĐỘ CAO & VẬN TỐC ĐỨNG Z) ────────────────────
    TUNE_ALT_POS_P                = 17,  // PID_ALT_POS_P (P vị trí độ cao)
    TUNE_ALT_VEL_P                = 18,  // PID_ALT_P (P vận tốc leo/hạ)
    TUNE_ALT_VEL_I                = 19,  // PID_ALT_I (I bù trọng lực/sụt pin)
    TUNE_ALT_VEL_D                = 20,  // PID_ALT_D (D hãm dập rung độ cao)

    // ── 4. VÒNG POSITION HOLD (VỊ TRÍ & VẬN TỐC NGANG GPS 2D) ──────────────
    TUNE_POS_POS_P                = 21,  // PID_POS_P (P vị trí GPS)
    TUNE_POS_VEL_P                = 22,  // PID_VEL_XY_P (P vận tốc ngang)
    TUNE_POS_VEL_I                = 23,  // PID_VEL_XY_I (I bù gió tạt ngang)
    TUNE_POS_VEL_D                = 24   // PID_VEL_XY_D (D hãm phanh chống vọt lố)
};

class Ch6Tuner {
private:
    TuneParamType _type;
    float         _minVal;
    float         _maxVal;
    float         _currentVal;

    uint16_t      _initialPwm; // Vị trí xung ban đầu khi nhận lệnh SET_TUNE
    uint16_t      _lastPwm;    // Vị trí xung lần cập nhật hợp lệ gần nhất
    bool          _isLocked;   // Cờ Soft-Pickup: chỉ mở khóa khi xoay lệch >= 15us

    void  applyParamValue(TuneParamType type, float val);
    float readCurrentParamValue(TuneParamType type);

public:
    Ch6Tuner();

    void init();
    void setTuneConfig(uint8_t paramId, float minVal, float maxVal, uint16_t currentPwm);
    void disable();

    // Gọi ở tần số 50Hz. Trả về true nếu giá trị PID thực sự thay đổi
    bool update(uint16_t currentPwm, bool isFailsafe);

    TuneParamType getType()         const { return _type; }
    float         getCurrentValue() const { return _currentVal; }
    float         getMinVal()       const { return _minVal; }
    float         getMaxVal()       const { return _maxVal; }
    uint16_t      getLastPwm()      const { return _lastPwm; }
    bool          isLocked()        const { return _isLocked; }
    bool          isActive()        const { return (_type != TUNE_NONE); }

    const char*        getParamName() const;
    static const char* getParamNameById(uint8_t id);
};

extern Ch6Tuner ch6Tuner;

#endif // CH6_TUNER_H
