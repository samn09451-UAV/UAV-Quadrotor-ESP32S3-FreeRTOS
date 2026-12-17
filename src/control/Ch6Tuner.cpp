#include "Ch6Tuner.h"

Ch6Tuner ch6Tuner;

Ch6Tuner::Ch6Tuner()
    : _type(TUNE_NONE),
      _minVal(0.0f),
      _maxVal(0.0f),
      _currentVal(0.0f),
      _initialPwm(1500),
      _lastPwm(1500),
      _isLocked(false) {
}

void Ch6Tuner::init() {
    disable();
}

void Ch6Tuner::disable() {
    _type = TUNE_NONE;
    _isLocked = false;
}

float Ch6Tuner::readCurrentParamValue(TuneParamType type) {
    switch (type) {
        case TUNE_RATE_ROLL_P:        return KP_RATE_ROLL;
        case TUNE_RATE_ROLL_I:        return KI_RATE_ROLL;
        case TUNE_RATE_ROLL_D:        return KD_RATE_ROLL;
        case TUNE_RATE_PITCH_P:       return KP_RATE_PITCH;
        case TUNE_RATE_PITCH_I:       return KI_RATE_PITCH;
        case TUNE_RATE_PITCH_D:       return KD_RATE_PITCH;
        case TUNE_RATE_ROLL_PITCH_P:  return KP_RATE_ROLL;
        case TUNE_RATE_ROLL_PITCH_I:  return KI_RATE_ROLL;
        case TUNE_RATE_ROLL_PITCH_D:  return KD_RATE_ROLL;
        case TUNE_RATE_YAW_P:         return KP_RATE_YAW;
        case TUNE_RATE_YAW_I:         return KI_RATE_YAW;
        case TUNE_RATE_YAW_D:         return KD_RATE_YAW;
        case TUNE_ANGLE_ROLL_P:       return KP_ANGLE_ROLL;
        case TUNE_ANGLE_PITCH_P:      return KP_ANGLE_PITCH;
        case TUNE_ANGLE_ROLL_PITCH_P: return KP_ANGLE_ROLL;
        case TUNE_ANGLE_YAW_P:        return KP_ANGLE_YAW;
        case TUNE_ALT_POS_P:          return PID_ALT_POS_P;
        case TUNE_ALT_VEL_P:          return PID_ALT_P;
        case TUNE_ALT_VEL_I:          return PID_ALT_I;
        case TUNE_ALT_VEL_D:          return PID_ALT_D;
        case TUNE_POS_POS_P:          return PID_POS_P;
        case TUNE_POS_VEL_P:          return PID_VEL_XY_P;
        case TUNE_POS_VEL_I:          return PID_VEL_XY_I;
        case TUNE_POS_VEL_D:          return PID_VEL_XY_D;
        default:                      return 0.0f;
    }
}

void Ch6Tuner::applyParamValue(TuneParamType type, float val) {
    switch (type) {
        case TUNE_RATE_ROLL_P:
            KP_RATE_ROLL = val;
            break;
        case TUNE_RATE_ROLL_I:
            KI_RATE_ROLL = val;
            break;
        case TUNE_RATE_ROLL_D:
            KD_RATE_ROLL = val;
            break;

        case TUNE_RATE_PITCH_P:
            KP_RATE_PITCH = val;
            break;
        case TUNE_RATE_PITCH_I:
            KI_RATE_PITCH = val;
            break;
        case TUNE_RATE_PITCH_D:
            KD_RATE_PITCH = val;
            break;

        // Đồng bộ cả 2 trục Roll và Pitch
        case TUNE_RATE_ROLL_PITCH_P:
            KP_RATE_ROLL = val;
            KP_RATE_PITCH = val;
            break;
        case TUNE_RATE_ROLL_PITCH_I:
            KI_RATE_ROLL = val;
            KI_RATE_PITCH = val;
            break;
        case TUNE_RATE_ROLL_PITCH_D:
            KD_RATE_ROLL = val;
            KD_RATE_PITCH = val;
            break;

        case TUNE_RATE_YAW_P:
            KP_RATE_YAW = val;
            break;
        case TUNE_RATE_YAW_I:
            KI_RATE_YAW = val;
            break;
        case TUNE_RATE_YAW_D:
            KD_RATE_YAW = val;
            break;

        case TUNE_ANGLE_ROLL_P:
            KP_ANGLE_ROLL = val;
            break;
        case TUNE_ANGLE_PITCH_P:
            KP_ANGLE_PITCH = val;
            break;
        case TUNE_ANGLE_ROLL_PITCH_P:
            KP_ANGLE_ROLL = val;
            KP_ANGLE_PITCH = val;
            break;
        case TUNE_ANGLE_YAW_P:
            KP_ANGLE_YAW = val;
            break;

        case TUNE_ALT_POS_P:
            PID_ALT_POS_P = val;
            break;
        case TUNE_ALT_VEL_P:
            PID_ALT_P = val;
            break;
        case TUNE_ALT_VEL_I:
            PID_ALT_I = val;
            break;
        case TUNE_ALT_VEL_D:
            PID_ALT_D = val;
            break;

        case TUNE_POS_POS_P:
            PID_POS_P = val;
            break;
        case TUNE_POS_VEL_P:
            PID_VEL_XY_P = val;
            break;
        case TUNE_POS_VEL_I:
            PID_VEL_XY_I = val;
            break;
        case TUNE_POS_VEL_D:
            PID_VEL_XY_D = val;
            break;

        default:
            break;
    }
}

void Ch6Tuner::setTuneConfig(uint8_t paramId, float minVal, float maxVal, uint16_t currentPwm) {
    if (paramId == 0 || paramId > 24) {
        disable();
        return;
    }

    if (minVal > maxVal) {
        float tmp = minVal;
        minVal = maxVal;
        maxVal = tmp;
    }

    _type = (TuneParamType)paramId;
    _minVal = minVal;
    _maxVal = maxVal;

    // Ràng buộc 1: Kẹp biên an toàn 1000 - 2000 us
    uint16_t clampedPwm = constrain(currentPwm, 1000, 2000);
    _initialPwm = clampedPwm;
    _lastPwm = clampedPwm;

    // Ràng buộc 2: Kích hoạt cờ Soft-Pickup (Lock)
    // CHƯA ghi đè giá trị PID vào RAM ngay lập tức!
    _isLocked = true;
    _currentVal = readCurrentParamValue(_type);
}

bool Ch6Tuner::update(uint16_t currentPwm, bool isFailsafe) {
    // Ràng buộc 1: Nếu tắt tuning hoặc mất sóng RC Failsafe -> Giữ nguyên, không cập nhật
    if (_type == TUNE_NONE || isFailsafe) {
        return false;
    }

    // Kẹp biên cứng dải xung CH6
    currentPwm = constrain(currentPwm, 1000, 2000);

    // Ràng buộc 2: Cơ chế chống giật Soft-Pickup (Lock)
    // Chỉ khi người dùng chủ động xoay lệch khỏi vị trí ban đầu >= 15us mới bắt đầu mở khóa
    if (_isLocked) {
        int diffFromInitial = abs((int)currentPwm - (int)_initialPwm);
        if (diffFromInitial >= 15) {
            _isLocked = false;
        } else {
            return false; // Vẫn đang khóa, không ghi đè PID
        }
    }

    // Ràng buộc 2: Bộ lọc Deadband (chỉ tính lại khi xung lệch >= 4us so với lần trước)
    int diffFromLast = abs((int)currentPwm - (int)_lastPwm);
    if (diffFromLast < 4) {
        return false; // Bỏ qua dao động nhiễu nhỏ
    }

    _lastPwm = currentPwm;

    // Ánh xạ 1000 - 2000 us sang [minVal, maxVal]
    float ratio = (float)(currentPwm - 1000) / 1000.0f;
    ratio = constrain(ratio, 0.0f, 1.0f);
    _currentVal = _minVal + ratio * (_maxVal - _minVal);

    // Gán ngay vào biến PID trong RAM
    applyParamValue(_type, _currentVal);

    return true; // Báo hiệu giá trị PID đã thực sự thay đổi
}

const char* Ch6Tuner::getParamName() const {
    return getParamNameById((uint8_t)_type);
}

const char* Ch6Tuner::getParamNameById(uint8_t id) {
    switch ((TuneParamType)id) {
        case TUNE_NONE:                     return "NONE";
        case TUNE_RATE_ROLL_P:              return "ROLL_RATE_P";
        case TUNE_RATE_ROLL_I:              return "ROLL_RATE_I";
        case TUNE_RATE_ROLL_D:              return "ROLL_RATE_D";
        case TUNE_RATE_PITCH_P:             return "PITCH_RATE_P";
        case TUNE_RATE_PITCH_I:             return "PITCH_RATE_I";
        case TUNE_RATE_PITCH_D:             return "PITCH_RATE_D";
        case TUNE_RATE_ROLL_PITCH_P:        return "ROLL_PITCH_RATE_P";
        case TUNE_RATE_ROLL_PITCH_I:        return "ROLL_PITCH_RATE_I";
        case TUNE_RATE_ROLL_PITCH_D:        return "ROLL_PITCH_RATE_D";
        case TUNE_RATE_YAW_P:               return "YAW_RATE_P";
        case TUNE_RATE_YAW_I:               return "YAW_RATE_I";
        case TUNE_RATE_YAW_D:               return "YAW_RATE_D";
        case TUNE_ANGLE_ROLL_P:             return "ROLL_ANGLE_P";
        case TUNE_ANGLE_PITCH_P:            return "PITCH_ANGLE_P";
        case TUNE_ANGLE_ROLL_PITCH_P:       return "ROLL_PITCH_ANGLE_P";
        case TUNE_ANGLE_YAW_P:              return "YAW_ANGLE_P";
        case TUNE_ALT_POS_P:                return "ALT_POS_P";
        case TUNE_ALT_VEL_P:                return "ALT_VEL_P";
        case TUNE_ALT_VEL_I:                return "ALT_VEL_I";
        case TUNE_ALT_VEL_D:                return "ALT_VEL_D";
        case TUNE_POS_POS_P:                return "POS_POS_P";
        case TUNE_POS_VEL_P:                return "POS_VEL_P";
        case TUNE_POS_VEL_I:                return "POS_VEL_I";
        case TUNE_POS_VEL_D:                return "POS_VEL_D";
        default:                            return "UNKNOWN";
    }
}
