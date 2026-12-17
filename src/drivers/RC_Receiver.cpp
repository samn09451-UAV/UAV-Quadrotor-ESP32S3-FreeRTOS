#include "RC_Receiver.h"
#include "../config/Config.h"
#include <Preferences.h>
#include "EspNowManager.h"

// ============================================================
// DANH SÁCH 4 CẤU HÌNH GIAO THỨC TỰ ĐỘNG DÒ TÌM
// Khớp 100% với file Test_CRSF_Receiver.ino đã test thành công 111Hz
// ============================================================
static const ProtocolProfile PROFILES[] = {
    { "CRSF (420000 baud - Non-Invert)",    420000, SERIAL_8N1, false },
    { "CRSF (115200 baud - Non-Invert)",    115200, SERIAL_8N1, false },
    { "SBUS (100000 baud - Inverted)",       100000, SERIAL_8E2, true  },
    { "SBUS (100000 baud - Non-Invert)",    100000, SERIAL_8E2, false }
};
static const uint8_t NUM_PROFILES = sizeof(PROFILES) / sizeof(PROFILES[0]);

// ============================================================
// BỘ TÍNH CRC-8 CHO CRSF (Đa thức 0xD5)
// ============================================================
uint8_t RC_Receiver::crsfCRC8(const uint8_t* data, uint8_t len) {
    uint8_t crc = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : (crc << 1);
        }
    }
    return crc;
}

// ============================================================
// HÀM CHUYỂN ĐỔI PROFILE CỔNG SERIAL1
// ============================================================
void RC_Receiver::applyProfile(uint8_t idx) {
    if (idx >= NUM_PROFILES) idx = 0;
    _currentProfile = idx;
    Serial1.end();
    delay(20);
    Serial.printf("\n[RC DÒ TỰ ĐỘNG] Thử cấu hình: %s ...\n", PROFILES[idx].name);
    Serial1.begin(PROFILES[idx].baud, PROFILES[idx].config, RC_RX_PIN, RC_TX_PIN, PROFILES[idx].invert);
    _rxIdx = 0;
}

// ============================================================
// CONSTRUCTOR
// ============================================================
RC_Receiver::RC_Receiver() : _rxIdx(0), _mutex(nullptr),
                           totalBytesReceived(0), totalPacketsReceived(0),
                           _currentProfile(0), _isProtocolLocked(false), _lastProfileSwitchTime(0) {
    rollAngle   = 0.0f;
    pitchAngle  = 0.0f;
    yawRate     = 0.0f;
    throttlePWM = 1000.0f;
    armPWM      = 1000.0f;
    modePWM     = 1000.0f;
    rollPWM     = 1500;
    pitchPWM    = 1500;
    yawPWM      = 1500;
    ch6PWM_val  = 1500.0f;
    ch6PWM      = 1500;
    ch8PWM_val  = 1000.0f;
    ch8PWM      = 1000;

    lastSignalTime = 0;
    failsafeActive = true;

    memset(_rxBuffer, 0, sizeof(_rxBuffer));
    memset(_rcChannelsRaw, 0, sizeof(_rcChannelsRaw));
}

// ============================================================
// INIT - Khởi tạo bộ thu và nạp NVS Calib
// ============================================================
void RC_Receiver::init() {
    if (!_mutex) {
        _mutex = xSemaphoreCreateMutex();
    }
    _rxIdx = 0;
    totalBytesReceived = 0;
    totalPacketsReceived = 0;
    _isProtocolLocked = false;
    _currentProfile = 0;
    _lastProfileSwitchTime = millis();
    lastSignalTime = 0;
    failsafeActive = true;

    Serial1.setRxBufferSize(2048);
    // Bắt đầu bằng profile đầu tiên
    applyProfile(_currentProfile);

    // Xả sạch rác ban đầu
    while (Serial1.available()) Serial1.read();

    // Nạp giá trị calib Flash NVS
    Preferences prefs;
    prefs.begin("rc_calib", true);
    for (int i = 0; i < 8; i++) {
        char keyMin[16], keyMax[16];
        snprintf(keyMin, sizeof(keyMin), "ch_min_%d", i);
        snprintf(keyMax, sizeof(keyMax), "ch_max_%d", i);

        int defMin = 172;
        int defMax = 1811;
        if (i == 0)      { defMin = RC_ROLL_MIN;      defMax = RC_ROLL_MAX; }
        else if (i == 1) { defMin = RC_PITCH_MIN;    defMax = RC_PITCH_MAX; }
        else if (i == 2) { defMin = RC_THROTTLE_MIN; defMax = RC_THROTTLE_MAX; }
        else if (i == 3) { defMin = RC_YAW_MIN;      defMax = RC_YAW_MAX; }

        chMin[i] = prefs.getInt(keyMin, defMin);
        chMax[i] = prefs.getInt(keyMax, defMax);
    }
    prefs.end();
}

// ============================================================
// GIẢI MÃ 16 KÊNH 11-BIT (DÙNG CHUNG CHO CẢ CRSF VÀ SBUS)
// ============================================================
void RC_Receiver::unpackChannels(const uint8_t* p) {
    _rcChannelsRaw[0]  = ((p[0])       | (uint16_t)(p[1]  << 8)) & 0x07FF;
    _rcChannelsRaw[1]  = ((p[1]  >> 3) | (uint16_t)(p[2]  << 5)) & 0x07FF;
    _rcChannelsRaw[2]  = ((p[2]  >> 6) | (uint16_t)(p[3]  << 2) | (uint16_t)(p[4] << 10)) & 0x07FF;
    _rcChannelsRaw[3]  = ((p[4]  >> 1) | (uint16_t)(p[5]  << 7)) & 0x07FF;
    _rcChannelsRaw[4]  = ((p[5]  >> 4) | (uint16_t)(p[6]  << 4)) & 0x07FF;
    _rcChannelsRaw[5]  = ((p[6]  >> 7) | (uint16_t)(p[7]  << 1) | (uint16_t)(p[8]  << 9))  & 0x07FF;
    _rcChannelsRaw[6]  = ((p[8]  >> 2) | (uint16_t)(p[9]  << 6)) & 0x07FF;
    _rcChannelsRaw[7]  = ((p[9]  >> 5) | (uint16_t)(p[10] << 3)) & 0x07FF;
    _rcChannelsRaw[8]  = ((p[11])      | (uint16_t)(p[12] << 8)) & 0x07FF;
    _rcChannelsRaw[9]  = ((p[12] >> 3) | (uint16_t)(p[13] << 5)) & 0x07FF;
    _rcChannelsRaw[10] = ((p[13] >> 6) | (uint16_t)(p[14] << 2) | (uint16_t)(p[15] << 10)) & 0x07FF;
    _rcChannelsRaw[11] = ((p[15] >> 1) | (uint16_t)(p[16] << 7)) & 0x07FF;
    _rcChannelsRaw[12] = ((p[16] >> 4) | (uint16_t)(p[17] << 4)) & 0x07FF;
    _rcChannelsRaw[13] = ((p[17] >> 7) | (uint16_t)(p[18] << 1) | (uint16_t)(p[19] << 9)) & 0x07FF;
    _rcChannelsRaw[14] = ((p[19] >> 2) | (uint16_t)(p[20] << 6)) & 0x07FF;
    _rcChannelsRaw[15] = ((p[20] >> 5) | (uint16_t)(p[21] << 3)) & 0x07FF;

    // Chuyển sang microsecond (1000 - 2000 us) theo thông số Calib thực tế của từng kênh
    auto rawToUs = [this](uint16_t v, uint8_t ch) -> float {
        int span = (ch < 8) ? (chMax[ch] - chMin[ch]) : 0;
        // Kiểm tra an toàn: Nếu span < 200 (chưa calib hoặc lỗi Flash), fallback về chuẩn CRSF 172..1811
        if (span < 200) {
            span = 1811 - 172;
            float us = (float)(v - 172) * 1000.0f / (float)span + 1000.0f;
            return constrain(us, 1000.0f, 2000.0f);
        }
        float us = (float)(v - chMin[ch]) * 1000.0f / (float)span + 1000.0f;
        return constrain(us, 1000.0f, 2000.0f);
    };

    float us0 = rawToUs(_rcChannelsRaw[0], 0); // Roll (Ch1)
    float us1 = rawToUs(_rcChannelsRaw[1], 1); // Pitch (Ch2)
    float us2 = rawToUs(_rcChannelsRaw[2], 2); // Throttle (Ch3)
    float us3 = rawToUs(_rcChannelsRaw[3], 3); // Yaw (Ch4)
    float us4 = rawToUs(_rcChannelsRaw[4], 4); // ARM (Ch5)
    float us5 = rawToUs(_rcChannelsRaw[5], 5); // TUNE (Ch6 - Núm xoay Tuning)
    float us6 = rawToUs(_rcChannelsRaw[6], 6); // MODE (Ch7)
    float us7 = rawToUs(_rcChannelsRaw[7], 7); // AUTO (Ch8)

    // Kẹp biên an toàn tuyệt đối cho Ch6 Tuning & Ch8 Auto (1000 - 2000 us)
    us5 = constrain(us5, 1000.0f, 2000.0f);
    us7 = constrain(us7, 1000.0f, 2000.0f);

    float tempThrottle = constrain(us2, 1000.0f, 2000.0f);
    if (tempThrottle < 1030.0f) tempThrottle = 1000.0f;

    // Tuyến tính hóa trực tiếp 1000 - 2000us thành góc nghiêng / tốc độ góc
    // (Vùng chết và deadband do tay điều khiển TX15 / EdgeTX quản lý trực tiếp)
    float tempRoll  = (us0 - 1500.0f) * (45.0f / 500.0f);
    float tempPitch = (us1 - 1500.0f) * (45.0f / 500.0f);
    float tempYaw   = (us3 - 1500.0f) * (150.0f / 500.0f);

    // Ghi an toàn vào biến nội bộ qua Mutex
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        rollAngle   = tempRoll;
        pitchAngle  = tempPitch;
        throttlePWM = tempThrottle;
        yawRate     = tempYaw;
        armPWM      = us4;
        modePWM     = us6;
        rollPWM     = (uint16_t)constrain(us0, 1000.0f, 2000.0f);
        pitchPWM    = (uint16_t)constrain(us1, 1000.0f, 2000.0f);
        yawPWM      = (uint16_t)constrain(us3, 1000.0f, 2000.0f);
        ch6PWM_val  = us5;
        ch6PWM      = (uint16_t)us5;
        ch8PWM_val  = us7;
        ch8PWM      = (uint16_t)us7;
        failsafeActive = false;
        lastSignalTime = millis();
        xSemaphoreGive(_mutex);
    }
}

// ============================================================
// BỘ DÒ PARSER TỰ ĐỘNG (HỖ TRỢ CẢ CRSF VÀ SBUS)
// ============================================================
bool RC_Receiver::parseByteAuto(uint8_t b) {
    // 1. KIỂM TRA ĐỊNH DẠNG SBUS: Bắt đầu bằng 0x0F, dài đúng 25 bytes, kết thúc bằng 0x00
    if (_currentProfile >= 2) {
        if (_rxIdx == 0 && b != 0x0F) return false;
        _rxBuffer[_rxIdx++] = b;
        if (_rxIdx == 25) {
            bool validSbus = (_rxBuffer[0] == 0x0F && (_rxBuffer[24] == 0x00 || (_rxBuffer[24] & 0x0F) == 0x00));
            if (validSbus) {
                unpackChannels(&_rxBuffer[1]);
                _rxIdx = 0;
                return true;
            }
            _rxIdx = 0;
        }
        return false;
    }

    // 2. KIỂM TRA ĐỊNH DẠNG CRSF: Bắt đầu bằng 0xC8, 0xEE, 0xEA, 0xEC
    if (_rxIdx == 0) {
        if (b != 0xC8 && b != 0xEE && b != 0xEA && b != 0xEC) return false;
    }
    _rxBuffer[_rxIdx++] = b;

    if (_rxIdx >= 2) {
        uint8_t len = _rxBuffer[1];
        uint8_t total = len + 2;
        if (len < 3 || total > sizeof(_rxBuffer)) { _rxIdx = 0; return false; }

        if (_rxIdx >= total) {
            uint8_t type = _rxBuffer[2];
            uint8_t crc  = _rxBuffer[total - 1];
            if (crsfCRC8(&_rxBuffer[2], len - 1) == crc) {
                if (type == 0x16 && len >= 24) {
                    unpackChannels(&_rxBuffer[3]);
                    _rxIdx = 0;
                    return true;
                }
            }
            _rxIdx = 0;
        }
    }
    return false;
}

// ============================================================
// LẤY TÊN GIAO THỨC ĐANG HOẠT ĐỘNG
// ============================================================
const char* RC_Receiver::getActiveProtocol() const {
    if (_currentProfile < NUM_PROFILES) {
        return PROFILES[_currentProfile].name;
    }
    return "UNKNOWN";
}

// ============================================================
// UPDATE - Đọc và giải mã gói tin từ Receiver (CRSF / SBUS)
// ============================================================
bool RC_Receiver::update() {
    bool gotPacket = false;

    // Đọc TẤT CẢ bytes hiện có trong buffer Serial (non-blocking)
    while (Serial1.available()) {
        uint8_t b = Serial1.read();
        totalBytesReceived++;

        if (parseByteAuto(b)) {
            totalPacketsReceived++;
            gotPacket = true;

            // Nếu đây là lần đầu giải mã thành công -> KHÓA VĨNH VIỄN VÀO GIAO THỨC NÀY!
            if (!_isProtocolLocked) {
                _isProtocolLocked = true;
                Serial.println("\n********************************************************************************");
                Serial.printf("🎉 CHÚC MỪNG! ĐÃ TÌM THẤY VÀ KHÓA GIAO THỨC TAY CẦM: %s\n", PROFILES[_currentProfile].name);
                Serial.println("********************************************************************************\n");
                espNetwork.sendGCSMessage(0, "RC: Da khoa %s", PROFILES[_currentProfile].name);
            }
        }
    }

    // Lấy timestamp SAU KHI đã đọc xong toàn bộ bytes từ UART
    uint32_t now = millis();

    // NẾU CHƯA KHÓA ĐƯỢC GIAO THỨC: Tự động đổi cấu hình mỗi 2.5 giây
    if (!_isProtocolLocked) {
        if (now - _lastProfileSwitchTime >= 2500) {
            _currentProfile = (_currentProfile + 1) % NUM_PROFILES;
            applyProfile(_currentProfile);
            _lastProfileSwitchTime = now;
        }
    }

    // FAILSAFE TIMEOUT (Mất sóng > 1000ms)
    // Điều kiện: Chỉ kiểm tra khi đã từng có tín hiệu (lastSignalTime > 0), 
    // bảo vệ tuyệt đối chống tràn số âm bằng điều kiện now >= lastSignalTime
    if (lastSignalTime > 0 && now >= lastSignalTime && (now - lastSignalTime > FAILSAFE_TIMEOUT)) {
        if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (!failsafeActive) {
                failsafeActive = true;
                rollAngle   = 0.0f;
                pitchAngle  = 0.0f;
                yawRate     = 0.0f;
                throttlePWM = 1000.0f;
                armPWM      = 1000.0f;
                modePWM     = 1000.0f;
                rollPWM     = 1500;
                pitchPWM    = 1500;
                yawPWM      = 1500;
                ch6PWM_val  = 1500.0f;
                ch6PWM      = 1500;
                ch8PWM_val  = 1000.0f;
                ch8PWM      = 1000;
            }
            xSemaphoreGive(_mutex);
        }
        
        // Rate-limit cảnh báo Failsafe (tối đa 1 lần mỗi 3 giây) để không tràn GCS Queue
        static uint32_t lastFailsafeReport = 0;
        if (now - lastFailsafeReport >= 3000) {
            lastFailsafeReport = now;
            Serial.println("[CRITICAL] MAT SONG RC (TIMEOUT)! KICH HOAT FAILSAFE!");
            espNetwork.sendGCSMessage(3, "FAILSAFE! Mat song RC > 1s!");
        }
    }

    return gotPacket;
}

// ============================================================
// readRCData - GIỮ NGUYÊN 100% như code cũ
// Đọc atomic snapshot tất cả kênh RC (thread-safe)
// ============================================================
bool RC_Receiver::readRCData(RCData &out) {
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        out.roll       = rollAngle;
        out.pitch      = pitchAngle;
        out.yaw        = yawRate;
        out.throttle   = throttlePWM;
        out.arm        = armPWM;
        out.mode       = modePWM;
        out.rollPWM    = rollPWM;
        out.pitchPWM   = pitchPWM;
        out.yawPWM     = yawPWM;
        out.ch6PWM     = ch6PWM;
        out.ch6        = ch6PWM_val;
        out.ch8PWM     = ch8PWM;
        out.ch8        = ch8PWM_val;
        out.isFailsafe = failsafeActive;
        xSemaphoreGive(_mutex);
        return true;
    }
    return false;
}

// ── GETTER CŨ GIỮ NGUYÊN 100% ─────────────────────────────────────────────
float RC_Receiver::getRoll() {
    float val = 0.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = rollAngle;
        xSemaphoreGive(_mutex);
    }
    return val;
}

float RC_Receiver::getPitch() {
    float val = 0.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = pitchAngle;
        xSemaphoreGive(_mutex);
    }
    return val;
}

float RC_Receiver::getYaw() {
    float val = 0.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = yawRate;
        xSemaphoreGive(_mutex);
    }
    return val;
}

float RC_Receiver::getThrottle() {
    float val = 1000.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = throttlePWM;
        xSemaphoreGive(_mutex);
    }
    return val;
}

float RC_Receiver::getArmChannel() {
    float val = 1000.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = armPWM;
        xSemaphoreGive(_mutex);
    }
    return val;
}

float RC_Receiver::getModeChannel() {
    float val = 1000.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = modePWM;
        xSemaphoreGive(_mutex);
    }
    return val;
}

float RC_Receiver::getCh6Channel() {
    float val = 1500.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = ch6PWM_val;
        xSemaphoreGive(_mutex);
    }
    return val;
}

uint16_t RC_Receiver::getCh6PWM() {
    uint16_t val = 1500;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = ch6PWM;
        xSemaphoreGive(_mutex);
    }
    return val;
}

float RC_Receiver::getCh8Channel() {
    float val = 1000.0f;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = ch8PWM_val;
        xSemaphoreGive(_mutex);
    }
    return val;
}

uint16_t RC_Receiver::getCh8PWM() {
    uint16_t val = 1000;
    if (_mutex && xSemaphoreTake(_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        val = ch8PWM;
        xSemaphoreGive(_mutex);
    }
    return val;
}

int RC_Receiver::getRawChannel(int channel) {
    if (channel >= 0 && channel < 16) {
        return (int)_rcChannelsRaw[channel]; // Trả về giá trị thô (172-1811)
    }
    return 0;
}

// ============================================================
// runCalibration - CẬP NHẬT dùng update() tự động
// Logic calib giữ nguyên, chỉ đổi nguồn dữ liệu
// ============================================================
void RC_Receiver::runCalibration() {
    Serial.println("\n==================================================");
    Serial.println("--- BAT DAU HIEU CHUAN TAY CAM (RC CALIBRATION) ---");
    Serial.println("Huong dan: Trong 8 giay toi, hay gat tat ca cac can dieu khien, cong tac");
    Serial.println("va num xoay (Roll, Pitch, Throttle, Yaw, Arm, Tuning Ch6, Mode) den het hanh trinh.");
    Serial.println("Chuan bi... 3... 2... 1... BAT DAU!");
    Serial.println("==================================================");
    delay(1000);

    int tempMin[8] = {2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000};
    int tempMax[8] = {172,  172,  172,  172,  172,  172,  172,  172};

    uint32_t startTime = millis();
    uint32_t lastPrint = 0;

    while (millis() - startTime < 8000) {
        if (update()) {
            for (int i = 0; i < 8; i++) {
                int val = (int)_rcChannelsRaw[i];
                if (val < tempMin[i]) tempMin[i] = val;
                if (val > tempMax[i]) tempMax[i] = val;
            }
        }

        if (millis() - lastPrint > 1000) {
            int secondsLeft = 8 - (int)((millis() - startTime) / 1000);
            Serial.printf("[CALIB] Con lai %d giay...\n", secondsLeft);
            espNetwork.sendGCSMessage(0, "Calib CRSF: Con lai %d giay...", secondsLeft);
            lastPrint = millis();
        }
        delay(5);
    }

    // --- KIỂM TRA AN TOÀN TRƯỚC KHI LƯU (GIỮ NGUYÊN như cũ) ---
    bool calibValid = true;
    for (int i = 0; i < 4; i++) {
        if (tempMax[i] - tempMin[i] < 200) {
            calibValid = false;
            break;
        }
    }

    if (!calibValid) {
        Serial.println("\n=================================");
        Serial.println("[ERROR] LOI HIEU CHUAN TAY CAM!");
        Serial.println("-> Nguyen nhan: Tay phat chua bat, mat song CRSF hoac quen chua gat het hanh trinh cac can.");
        Serial.println("-> He thong TU CHOI LUU de tranh gay tai nan (flyaway/lat drone).");
        Serial.println("-> Thong so calib cu van duoc giu nguyen.");
        Serial.println("=================================\n");
        espNetwork.sendGCSMessage(2, "Calib RC: THAT BAI (Gat thieu hoac chua bat Tx)");
        return;
    }

    // Lưu kết quả vào Flash NVS
    Preferences prefs;
    prefs.begin("rc_calib", false);

    Serial.println("\n=================================");
    Serial.println("--- KET QUA & KHOI LUU CALIB TAY CAM CRSF ---");
    for (int i = 0; i < 8; i++) {
        chMin[i] = tempMin[i];
        chMax[i] = tempMax[i];

        char keyMin[16], keyMax[16];
        snprintf(keyMin, sizeof(keyMin), "ch_min_%d", i);
        snprintf(keyMax, sizeof(keyMax), "ch_max_%d", i);
        prefs.putInt(keyMin, chMin[i]);
        prefs.putInt(keyMax, chMax[i]);

        String chName = "Kenh " + String(i + 1);
        switch (i) {
            case 0: chName = "Roll (Ch1)";     break;
            case 1: chName = "Pitch (Ch2)";    break;
            case 2: chName = "Throttle (Ch3)"; break;
            case 3: chName = "Yaw (Ch4)";      break;
            case 4: chName = "Arm (Ch5)";      break;
            case 5: chName = "Tuning (Ch6)";   break;
            case 6: chName = "Mode (Ch7)";     break;
        }
        Serial.printf("%s: Min = %d | Max = %d\n", chName.c_str(), chMin[i], chMax[i]);
    }
    prefs.end();
    Serial.println("[OK] Da tu dong ghi nho thong so Calib CRSF vao Flash NVS!");
    Serial.println("=================================\n");
    espNetwork.sendGCSMessage(0, "Calib RC CRSF: THANH CONG (Da luu Flash)");
}

// ============================================================
// TELEMETRY SECTION — Gửi dữ liệu cảm biến về TX15 qua CRSF
// TX15 (EdgeTX) sẽ tự động nhận diện và tạo sensor khi Discover
// ============================================================

// Gửi góc nghiêng (Frame 0x1E ATTITUDE)
// → TX15 tạo cảm biến: "Ptch" (Pitch), "Roll", "Yaw"
void RC_Receiver::sendAttitude(float roll_deg, float pitch_deg, float yaw_deg) {
    const float DEG2RAD = 3.14159f / 180.0f;
    // CRSF Attitude: đơn vị radian * 10000 (int16_t)
    int16_t r = (int16_t)(roll_deg  * DEG2RAD * 10000.0f);
    int16_t p = (int16_t)(pitch_deg * DEG2RAD * 10000.0f);
    int16_t y = (int16_t)(yaw_deg   * DEG2RAD * 10000.0f);

    uint8_t buf[10] = {
        0xC8,                              // Địa chỉ đích (FC address in CRSF)
        8,                                 // Frame length (không tính 2 byte đầu)
        0x1E,                              // Frame type: ATTITUDE
        (uint8_t)(p >> 8), (uint8_t)(p & 0xFF),  // Pitch (Big-Endian)
        (uint8_t)(r >> 8), (uint8_t)(r & 0xFF),  // Roll  (Big-Endian)
        (uint8_t)(y >> 8), (uint8_t)(y & 0xFF),  // Yaw   (Big-Endian)
        0                                  // CRC (tính bên dưới)
    };
    buf[9] = crsfCRC8(&buf[2], 7);
    Serial1.write(buf, sizeof(buf));
}

// Gửi tốc độ leo đứng (Frame 0x07 VARIO)
// → TX15 tạo cảm biến: "VSpd" (Vertical Speed, m/s)
void RC_Receiver::sendVario(float vspeed_mps) {
    int16_t v_cms = (int16_t)(vspeed_mps * 100.0f); // cm/s
    uint8_t buf[6] = {
        0xC8,                              // FC address in CRSF
        4,                                 // Length: Type(1) + Payload(2) + CRC(1) = 4
        0x07,                              // Frame type: VARIO
        (uint8_t)(v_cms >> 8),             // High byte (Big-Endian)
        (uint8_t)(v_cms & 0xFF),           // Low byte
        0                                  // CRC
    };
    buf[5] = crsfCRC8(&buf[2], 3);         // CRC tính trên Type(1) + Payload(2)
    Serial1.write(buf, sizeof(buf));
}

// Gửi chế độ bay (Frame 0x21 FLIGHT_MODE)
// → TX15 tạo cảm biến: "FM" (Flight Mode string)
void RC_Receiver::sendFlightMode(const char* modeStr) {
    uint8_t len = (uint8_t)strlen(modeStr);
    if (len > 10) len = 10; // Giới hạn an toàn trong buffer 16 bytes
    uint8_t buf[16];
    buf[0] = 0xC8;
    buf[1] = len + 3;  // Length: Type(1) + String(len) + Null(1) + CRC(1) = len + 3
    buf[2] = 0x21;     // Frame type: FLIGHT_MODE
    memcpy(&buf[3], modeStr, len);
    buf[3 + len] = '\0'; // Null terminator
    buf[4 + len] = crsfCRC8(&buf[2], len + 2); // CRC tính trên Type + String + Null
    Serial1.write(buf, len + 5);
}

// Gửi dữ liệu GPS (Frame 0x02 GPS)
// → TX15 tạo cảm biến: "GPS", "GSpd" (tốc độ), "Hdg" (hướng), "Alt", "Sats"
void RC_Receiver::sendGps(float lat, float lon, float spd_kmh,
                           float heading_deg, float alt_m, uint8_t sats) {
    int32_t  iLat = (int32_t)(lat * 1e7f);            // Độ * 10^7
    int32_t  iLon = (int32_t)(lon * 1e7f);            // Độ * 10^7
    uint16_t iSpd = (uint16_t)(spd_kmh * 10.0f);      // km/h * 10 (0.1 km/h resolution)
    uint16_t iHdg = (uint16_t)(heading_deg * 100.0f); // Độ * 100 (0.01° resolution)
    uint16_t iAlt = (uint16_t)(alt_m + 1000.0f);      // mét + offset 1000m (chuẩn CRSF)

    // Tổng frame = Sync(1) + Len(1) + Type(1) + Lat(4) + Lon(4) + Spd(2) + Hdg(2) + Alt(2) + Sats(1) + CRC(1) = 19 bytes
    uint8_t buf[19] = {
        0xC8, 17, 0x02,
        (uint8_t)(iLat >> 24), (uint8_t)(iLat >> 16),
        (uint8_t)(iLat >> 8),  (uint8_t)(iLat & 0xFF),
        (uint8_t)(iLon >> 24), (uint8_t)(iLon >> 16),
        (uint8_t)(iLon >> 8),  (uint8_t)(iLon & 0xFF),
        (uint8_t)(iSpd >> 8),  (uint8_t)(iSpd & 0xFF),
        (uint8_t)(iHdg >> 8),  (uint8_t)(iHdg & 0xFF),
        (uint8_t)(iAlt >> 8),  (uint8_t)(iAlt & 0xFF),
        sats,
        0  // CRC vị trí buf[18]
    };
    buf[18] = crsfCRC8(&buf[2], 16); // Tính CRC từ byte Type (0x02) đến Sats (16 bytes)
    Serial1.write(buf, sizeof(buf));
}

RC_Receiver rc;
