/*
 ================================================================================================
  DỰ ÁN: FLIGHT CONTROLLER ESP32-S3 (ĐỒ ÁN TỐT NGHIỆP)
  FILE TEST: Test_CRSF_Receiver.ino (PHIÊN BẢN TỰ ĐỘNG DÒ TÌM GIAO THỨC & BAUDRATE)
  MỤC ĐÍCH:
    - Tự động nhận diện Receiver của bạn đang chạy chuẩn gì:
        1. CRSF 420000 baud (Chuẩn ExpressLRS tốc độ cao)
        2. CRSF 115200 baud (Chuẩn Crossfire/ELRS tốc độ thường)
        3. SBUS 100000 baud Inverted (Chuẩn SBUS đảo cực truyền thống)
        4. SBUS 100000 baud Non-Inverted (Chuẩn SBUS thẳng)
    - Tự động KHÓA vào giao thức đúng và lập tức HIỂN THỊ CÁC KÊNH LÁI NGAY!
 ================================================================================================
*/

#include <Arduino.h>

#define RC_RX_PIN 48 // Chân nhận tín hiệu từ TX của Receiver
#define RC_TX_PIN 47 // Chân phát Telemetry sang RX của Receiver

// Danh sách cấu hình quét tự động
struct ProtocolProfile {
    const char* name;
    uint32_t    baud;
    uint32_t    config;
    bool        invert;
};

const ProtocolProfile PROFILES[] = {
    { "CRSF (420000 baud - Non-Invert)",    420000, SERIAL_8N1, false },
    { "CRSF (115200 baud - Non-Invert)",    115200, SERIAL_8N1, false },
    { "SBUS (100000 baud - Inverted)",       100000, SERIAL_8E2, true  },
    { "SBUS (100000 baud - Non-Invert)",    100000, SERIAL_8E2, false }
};
const uint8_t NUM_PROFILES = sizeof(PROFILES) / sizeof(PROFILES[0]);

uint8_t currentProfile = 0;
bool    isProtocolLocked = false;
uint32_t lastProfileSwitchTime = 0;

// Dữ liệu 16 kênh lái
uint16_t rcChannelsRaw[16];
struct {
    float roll_us, pitch_us, throttle_us, yaw_us, arm_us, mode_us;
} pwm;

struct {
    float rollAngleTarget, pitchAngleTarget, yawRateTarget, throttlePercent;
    bool  isArmed;
    const char* flightMode;
    bool  isFailsafe;
} cmd;

uint8_t rxBuffer[64];
uint8_t rxIdx = 0;

uint32_t totalBytesReceived = 0;
uint32_t packetCount = 0;
float    packetRateHz = 0.0f;
uint32_t lastStatsTime = 0;
uint32_t lastPrintTime = 0;
uint32_t lastValidTime = 0;

// ================================================================================================
// BỘ TÍNH CRC-8 CHO CRSF (Đa thức 0xD5)
// ================================================================================================
uint8_t crsfCRC8(const uint8_t* data, uint8_t len) {
    uint8_t crc = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : (crc << 1);
        }
    }
    return crc;
}

// ================================================================================================
// GIẢI MÃ 16 KÊNH 11-BIT (DÙNG CHUNG CHO CẢ CRSF VÀ SBUS)
// ================================================================================================
void unpackChannels(const uint8_t* p) {
    rcChannelsRaw[0]  = ((p[0])       | (uint16_t)(p[1]  << 8)) & 0x07FF;
    rcChannelsRaw[1]  = ((p[1]  >> 3) | (uint16_t)(p[2]  << 5)) & 0x07FF;
    rcChannelsRaw[2]  = ((p[2]  >> 6) | (uint16_t)(p[3]  << 2) | (uint16_t)(p[4] << 10)) & 0x07FF;
    rcChannelsRaw[3]  = ((p[4]  >> 1) | (uint16_t)(p[5]  << 7)) & 0x07FF;
    rcChannelsRaw[4]  = ((p[5]  >> 4) | (uint16_t)(p[6]  << 4)) & 0x07FF;
    rcChannelsRaw[5]  = ((p[6]  >> 7) | (uint16_t)(p[7]  << 1) | (uint16_t)(p[8]  << 9))  & 0x07FF;
    rcChannelsRaw[6]  = ((p[8]  >> 2) | (uint16_t)(p[9]  << 6)) & 0x07FF;
    rcChannelsRaw[7]  = ((p[9]  >> 5) | (uint16_t)(p[10] << 3)) & 0x07FF;
    rcChannelsRaw[8]  = ((p[11])      | (uint16_t)(p[12] << 8)) & 0x07FF;
    rcChannelsRaw[9]  = ((p[12] >> 3) | (uint16_t)(p[13] << 5)) & 0x07FF;
    rcChannelsRaw[10] = ((p[13] >> 6) | (uint16_t)(p[14] << 2) | (uint16_t)(p[15] << 10)) & 0x07FF;
    rcChannelsRaw[11] = ((p[15] >> 1) | (uint16_t)(p[16] << 7)) & 0x07FF;
    rcChannelsRaw[12] = ((p[16] >> 4) | (uint16_t)(p[17] << 4)) & 0x07FF;
    rcChannelsRaw[13] = ((p[17] >> 7) | (uint16_t)(p[18] << 1) | (uint16_t)(p[19] << 9)) & 0x07FF;
    rcChannelsRaw[14] = ((p[19] >> 2) | (uint16_t)(p[20] << 6)) & 0x07FF;
    rcChannelsRaw[15] = ((p[20] >> 5) | (uint16_t)(p[21] << 3)) & 0x07FF;

    // Chuyển sang microsecond
    auto rawToUs = [](uint16_t v) -> float {
        return (float)(v - 172) * 1000.0f / (1811.0f - 172.0f) + 1000.0f;
    };
    pwm.roll_us     = rawToUs(rcChannelsRaw[0]);
    pwm.pitch_us    = rawToUs(rcChannelsRaw[1]);
    pwm.throttle_us = constrain(rawToUs(rcChannelsRaw[2]), 1000.0f, 2000.0f);
    pwm.yaw_us      = rawToUs(rcChannelsRaw[3]);
    pwm.arm_us      = rawToUs(rcChannelsRaw[4]);
    pwm.mode_us     = rawToUs(rcChannelsRaw[6]);

    // ── VÙNG CHỐNG RƠ CƠ HỌC TRỤC PITCH (1440us đến 1565us) ──
    if (pwm.pitch_us >= 1440.0f && pwm.pitch_us <= 1565.0f) {
        cmd.pitchAngleTarget = 0.0f;
        pwm.pitch_us = 1500.0f; // Khóa tâm chuẩn 1500us
    } else if (pwm.pitch_us > 1565.0f) {
        cmd.pitchAngleTarget = (pwm.pitch_us - 1565.0f) * (45.0f / (2000.0f - 1565.0f));
    } else {
        cmd.pitchAngleTarget = (pwm.pitch_us - 1440.0f) * (45.0f / (1440.0f - 1000.0f));
    }

    // ── VÙNG CHỐNG TRÔI TRỤC ROLL ──
    if (pwm.roll_us >= 1485.0f && pwm.roll_us <= 1515.0f) {
        cmd.rollAngleTarget = 0.0f;
        pwm.roll_us = 1500.0f;
    } else if (pwm.roll_us > 1515.0f) {
        cmd.rollAngleTarget = (pwm.roll_us - 1515.0f) * (45.0f / (2000.0f - 1515.0f));
    } else {
        cmd.rollAngleTarget = (pwm.roll_us - 1485.0f) * (45.0f / (1485.0f - 1000.0f));
    }

    cmd.yawRateTarget    = (pwm.yaw_us - 1500.0f) * (150.0f / 500.0f);
    cmd.throttlePercent  = (pwm.throttle_us < 1030.0f) ? 0.0f : (pwm.throttle_us - 1000.0f) / 10.0f;
    cmd.isArmed          = (pwm.arm_us > 1500.0f);

    if (pwm.mode_us < 1300.0f)      cmd.flightMode = "POS HOLD";
    else if (pwm.mode_us < 1700.0f) cmd.flightMode = "ALT HOLD";
    else                            cmd.flightMode = "STABILIZE";

    cmd.isFailsafe = false;
}

// ================================================================================================
// BỘ DÒ PARSER TỰ ĐỘNG (HỖ TRỢ CẢ CRSF VÀ SBUS)
// ================================================================================================
bool parseByteAuto(uint8_t b) {
    // 1. KIỂM TRA ĐỊNH DẠNG SBUS: Bắt đầu bằng 0x0F, dài đúng 25 bytes, kết thúc bằng 0x00
    if (currentProfile >= 2) {
        if (rxIdx == 0 && b != 0x0F) return false;
        rxBuffer[rxIdx++] = b;
        if (rxIdx == 25) {
            bool validSbus = (rxBuffer[0] == 0x0F && (rxBuffer[24] == 0x00 || (rxBuffer[24] & 0x0F) == 0x00));
            if (validSbus) {
                unpackChannels(&rxBuffer[1]);
                rxIdx = 0;
                return true;
            }
            rxIdx = 0;
        }
        return false;
    }

    // 2. KIỂM TRA ĐỊNH DẠNG CRSF: Bắt đầu bằng 0xC8, 0xEE, 0xEA, 0xEC
    if (rxIdx == 0) {
        if (b != 0xC8 && b != 0xEE && b != 0xEA && b != 0xEC) return false;
    }
    rxBuffer[rxIdx++] = b;

    if (rxIdx >= 2) {
        uint8_t len = rxBuffer[1];
        uint8_t total = len + 2;
        if (len < 3 || total > sizeof(rxBuffer)) { rxIdx = 0; return false; }

        if (rxIdx >= total) {
            uint8_t type = rxBuffer[2];
            uint8_t crc  = rxBuffer[total - 1];
            if (crsfCRC8(&rxBuffer[2], len - 1) == crc) {
                if (type == 0x16 && len >= 24) {
                    unpackChannels(&rxBuffer[3]);
                    rxIdx = 0;
                    return true;
                }
            }
            rxIdx = 0;
        }
    }
    return false;
}

// Hàm chuyển đổi cổng Serial1 sang cấu hình mới
void applyProfile(uint8_t idx) {
    Serial1.end();
    delay(20);
    Serial.printf("\n[DÒ TỰ ĐỘNG] Thử cấu hình: %s ...\n", PROFILES[idx].name);
    Serial1.begin(PROFILES[idx].baud, PROFILES[idx].config, RC_RX_PIN, RC_TX_PIN, PROFILES[idx].invert);
    rxIdx = 0;
}

// ================================================================================================
// SETUP
// ================================================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n\n================================================================================");
    Serial.println("        ESP32-S3 AUTO-DETECT RECEIVER PROTOCOL (CRSF & SBUS SCANNER)");
    Serial.println("================================================================================");
    Serial.printf("  - Chân nhận (RX): GPIO %d\n", RC_RX_PIN);
    Serial.printf("  - Chân phát (TX): GPIO %d\n", RC_TX_PIN);
    Serial.println("  - Đang tự động quét tìm Baudrate và Giao thức phù hợp...");
    Serial.println("================================================================================\n");

    // Khởi tạo các kênh an toàn
    for (int i = 0; i < 16; i++) rcChannelsRaw[i] = 992;
    rcChannelsRaw[2] = 172; // Ga min
    rcChannelsRaw[4] = 172; // Disarm
    cmd.rollAngleTarget  = 0.0f;
    cmd.pitchAngleTarget = 0.0f;
    cmd.yawRateTarget    = 0.0f;
    cmd.throttlePercent  = 0.0f;
    cmd.isArmed          = false;
    cmd.flightMode       = "CHUA KET NOI";
    cmd.isFailsafe       = true;

    applyProfile(currentProfile);
    lastProfileSwitchTime = millis();
}

// ================================================================================================
// LOOP
// ================================================================================================
void loop() {
    // 1. Đọc UART và giải mã
    while (Serial1.available()) {
        uint8_t b = Serial1.read();
        totalBytesReceived++;

        if (parseByteAuto(b)) {
            packetCount++;
            lastValidTime = millis();

            // Nếu đây là lần đầu giải mã thành công -> KHÓA VĨNH VIỄN VÀO GIAO THỨC NÀY!
            if (!isProtocolLocked) {
                isProtocolLocked = true;
                Serial.println("\n\n********************************************************************************");
                Serial.printf("🎉 CHÚC MỪNG! ĐÃ TÌM THẤY GIAO THỨC: %s\n", PROFILES[currentProfile].name);
                Serial.println("   Hệ thống đã khóa cố định cấu hình này và bắt đầu hiển thị các kênh!");
                Serial.println("********************************************************************************\n");
            }
        }
    }

    uint32_t now = millis();

    // 2. NẾU CHƯA KHÓA ĐƯỢC GIAO THỨC: Tự động đổi cấu hình mỗi 2.5 giây
    if (!isProtocolLocked) {
        if (now - lastProfileSwitchTime >= 2500) {
            currentProfile = (currentProfile + 1) % NUM_PROFILES;
            applyProfile(currentProfile);
            lastProfileSwitchTime = now;
        }
    }

    // 3. Failsafe (mất tín hiệu > 1000ms)
    if (now - lastValidTime > 1000) {
        if (!cmd.isFailsafe) {
            cmd.isFailsafe = true;
            cmd.throttlePercent = 0.0f;
            cmd.isArmed = false;
        }
    }

    // 4. Tính tốc độ quét Hz mỗi 1 giây
    if (now - lastStatsTime >= 1000) {
        packetRateHz = (float)packetCount * 1000.0f / (now - lastStatsTime);
        packetCount = 0;
        lastStatsTime = now;
    }

    // 5. In kết quả hiển thị các kênh
    if (now - lastPrintTime >= (isProtocolLocked ? 200 : 1000)) {
        lastPrintTime = now;

        if (isProtocolLocked && !cmd.isFailsafe) {
            // ĐÃ KẾT NỐI: IN DÒNG THEO DÕI TRỰC TIẾP CÁC KÊNH LÁI!
            Serial.printf("[%4.0fHz] ROLL: %4.0fus (%+4.1f°) | PITCH: %4.0fus (%+4.1f°) | GA: %4.0fus (%3.0f%%) | YAW: %4.0fus | ARM: %-7s | MODE: %s\n",
                          packetRateHz,
                          pwm.roll_us, cmd.rollAngleTarget,
                          pwm.pitch_us, cmd.pitchAngleTarget,
                          pwm.throttle_us, cmd.throttlePercent,
                          pwm.yaw_us,
                          cmd.isArmed ? "ARMED" : "DISARM",
                          cmd.flightMode);
        } else if (!isProtocolLocked) {
            Serial.printf("  [ĐANG DÒ...] UART nhận %u bytes | Đang thử: %s | Đèn Rx sáng đặc chưa?\n",
                          totalBytesReceived, PROFILES[currentProfile].name);
        }
    }

    delay(2);
}
