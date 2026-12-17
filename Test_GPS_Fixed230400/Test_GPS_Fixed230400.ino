// ============================================================
//  TEST_GPS_FIXED230400 — CODE TEST GPS CỐ ĐỊNH 230400 BAUDRATE
//  Bo mạch: ESP32-S3
//
//  GPS: u-blox M10 (Chạy ở 230400 Baudrate)
//  CHÂN KẾT NỐI:
//    GPS TX -> ESP32 RX = GPIO 12
//    GPS RX -> ESP32 TX = GPIO 13
//    VCC    -> 5V
//    GND    -> GND
//
//  SERIAL MONITOR: 115200
// ============================================================

#include <Arduino.h>

#define GPS_RX_PIN 12
#define GPS_TX_PIN 13
#define GPS_BAUD   230400   // Cố định Baudrate chuẩn 230400 như u-center 2

#pragma pack(push, 1)
struct UBX_NAV_PVT {
    uint32_t iTOW;
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint8_t  hour;
    uint8_t  min;
    uint8_t  sec;
    uint8_t  valid;
    uint32_t tAcc;
    int32_t  nano;
    uint8_t  fixType;    // 0=NoFix, 2=2D, 3=3D
    uint8_t  flags;
    uint8_t  flags2;
    uint8_t  numSV;
    int32_t  lon;        // x1e-7 deg
    int32_t  lat;        // x1e-7 deg
    int32_t  height;     // mm
    int32_t  hMSL;       // mm
    uint32_t hAcc;       // mm
    uint32_t vAcc;       // mm
    int32_t  velN;       // mm/s
    int32_t  velE;       // mm/s
    int32_t  velD;       // mm/s
    int32_t  gSpeed;     // mm/s
    int32_t  headMot;
    uint32_t sAcc;
    uint32_t headAcc;
    uint16_t pDOP;       // x0.01
    uint8_t  reserved1[6];
    int32_t  headVeh;
    int32_t  magDec;
    uint16_t magAcc;
};
#pragma pack(pop)

UBX_NAV_PVT pvt;
uint8_t  ubxBuf[92];
uint16_t ubxIdx   = 0;
uint8_t  ubxCkA   = 0, ubxCkB = 0;
uint8_t  ubxClass = 0, ubxID  = 0;
uint16_t ubxLen   = 0;

enum UbxState {
    S_SYNC1, S_SYNC2, S_CLASS, S_ID,
    S_LEN1,  S_LEN2,  S_PAYLOAD, S_CKA, S_CKB
} ubxState = S_SYNC1;

uint32_t packetCount = 0;
uint32_t lastPrint = 0;

// Gửi lệnh UBX bật bản tin NAV-PVT ở Baudrate 230400 hiện tại
void enableNavPVT() {
    uint8_t cmdMsg[] = {
        0xB5, 0x62, 0x06, 0x01, 0x08, 0x00,
        0x01, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
        0x18, 0xE1
    };
    Serial2.write(cmdMsg, sizeof(cmdMsg));
    Serial2.flush();
}

// Set rate 5Hz ở Baudrate 230400
void setRate5Hz() {
    uint8_t cmdRate[] = {
        0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
        0xC8, 0x00, 0x01, 0x00, 0x01, 0x00,
        0xDE, 0x6A
    };
    Serial2.write(cmdRate, sizeof(cmdRate));
    Serial2.flush();
}

void parseUBX(uint8_t c) {
    switch (ubxState) {
    case S_SYNC1:
        if (c == 0xB5) ubxState = S_SYNC2;
        break;
    case S_SYNC2:
        ubxState = (c == 0x62) ? S_CLASS : S_SYNC1;
        break;
    case S_CLASS:
        ubxClass = c; ubxCkA = c; ubxCkB = c;
        ubxState = S_ID;
        break;
    case S_ID:
        ubxID = c; ubxCkA += c; ubxCkB += ubxCkA;
        ubxState = S_LEN1;
        break;
    case S_LEN1:
        ubxLen = c; ubxCkA += c; ubxCkB += ubxCkA;
        ubxState = S_LEN2;
        break;
    case S_LEN2:
        ubxLen |= ((uint16_t)c << 8);
        ubxCkA += c; ubxCkB += ubxCkA;
        ubxIdx = 0;
        ubxState = (ubxClass == 0x01 && ubxID == 0x07 && ubxLen == 92) ? S_PAYLOAD : S_SYNC1;
        break;
    case S_PAYLOAD:
        ubxBuf[ubxIdx++] = c;
        ubxCkA += c; ubxCkB += ubxCkA;
        if (ubxIdx >= ubxLen) ubxState = S_CKA;
        break;
    case S_CKA:
        ubxState = (c == ubxCkA) ? S_CKB : S_SYNC1;
        break;
    case S_CKB:
        if (c == ubxCkB) {
            memcpy(&pvt, ubxBuf, sizeof(pvt));
            packetCount++;
        }
        ubxState = S_SYNC1;
        break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n==================================================");
    Serial.println("  TEST GPS U-BLOX M10 TRỰC TIẾP Ở BAUDRATE 230400");
    Serial.println("==================================================");

    // Mở trực tiếp Serial2 ở tốc độ 230400 bps khớp với u-center 2
    Serial2.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    delay(200);

    Serial.println("[GPS] Đang gửi lệnh kích hoạt bản tin UBX-NAV-PVT (5Hz)...");
    setRate5Hz();
    delay(100);
    enableNavPVT();
    delay(200);

    Serial.println("[GPS] Đang lắng nghe gói tin từ GPS...\n");
}

void loop() {
    while (Serial2.available()) {
        parseUBX((uint8_t)Serial2.read());
    }

    if (millis() - lastPrint >= 1000) {
        lastPrint = millis();

        Serial.println("--------------------------------------------------");
        Serial.printf("[GPS @ 230400 bps] Tổng số gói tin NAV-PVT đã giải mã: %lu\n", packetCount);

        const char* fixStr = "NO FIX";
        if (pvt.fixType == 2) fixStr = "2D FIX";
        else if (pvt.fixType == 3) fixStr = "3D FIX";

        Serial.printf("  Trạng thái Fix: %s | Số vệ tinh: %d\n", fixStr, pvt.numSV);
        Serial.printf("  Vĩ độ (Lat)   : %.7f deg\n", pvt.lat * 1e-7);
        Serial.printf("  Kinh độ (Lon) : %.7f deg\n", pvt.lon * 1e-7);
        Serial.printf("  Độ cao MSL    : %.2f m\n", pvt.hMSL / 1000.0f);
        Serial.printf("  Thời gian UTC : %04d-%02d-%02d %02d:%02d:%02d\n",
                      pvt.year, pvt.month, pvt.day, pvt.hour, pvt.min, pvt.sec);
        Serial.println("--------------------------------------------------\n");
    }
}
