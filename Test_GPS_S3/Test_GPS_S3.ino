/*
 * Test_GPS_S3.ino
 * Chuong trinh test doc lap de doc du lieu tho va giai ma GPS tren ESP32-S3.
 * 
 * Dau noi phan cung:
 * - GPS TX  ->  ESP32-S3 GPIO 37 (RX2)
 * - GPS RX  ->  ESP32-S3 GPIO 38 (TX2)
 * - GPS 5V  ->  5V nguon sach
 * - GPS GND ->  GND
 */

#include <Arduino.h>

#define GPS_RX_PIN 12
#define GPS_TX_PIN 13
#define GPS_BAUDRATE 115200

// --- Khai bao may trang thai giai ma UBX ---
enum UBXState {
    WAIT_SYNC1,
    WAIT_SYNC2,
    WAIT_CLASS,
    WAIT_ID,
    WAIT_LEN1,
    WAIT_LEN2,
    PAYLOAD,
    CHECK_CKA,
    CHECK_CKB
};

#pragma pack(push, 1)
struct UBX_NAV_PVT_Payload {
    uint32_t iTOW;          // Thoi gian GPS (ms)
    uint16_t year;          // Nam
    uint8_t  month;         // Thang
    uint8_t  day;           // Ngay
    uint8_t  hour;          // Gio
    uint8_t  min;           // Phut
    uint8_t  sec;           // Giay
    uint8_t  valid;         
    uint32_t tAcc;          
    int32_t  nano;          
    uint8_t  gpsFix;        // Loai Fix: 0=NoFix, 2=2D, 3=3D, 4=GNSS
    uint8_t  flags;         
    uint8_t  flags2;        
    uint8_t  numSV;         // So ve tinh
    int32_t  lon;           // Kinh do (1e-7 deg)
    int32_t  lat;           // Vi do (1e-7 deg)
    int32_t  height;        
    int32_t  hMSL;          // Do cao so voi muc nuoc bien (mm)
    uint32_t hAcc;          
    uint32_t vAcc;          
    int32_t  velN;          
    int32_t  velE;          
    int32_t  velD;          
    int32_t  gSpeed;        // Van toc mat dat (mm/s)
    int32_t  headMot;       
    uint32_t sAcc;          
    uint32_t headAcc;       
    uint16_t pDOP;          
    uint8_t  reserved1[6];  
    int32_t  headVeh;       
    int32_t  magDec;        
    uint16_t magAcc;        
};
#pragma pack(pop)

UBXState ubxState = WAIT_SYNC1;
uint8_t ubxClass = 0;
uint8_t ubxID = 0;
uint16_t ubxLen = 0;
uint16_t payloadIndex = 0;
uint8_t payloadBuf[92]; 
uint8_t ckA = 0, ckB = 0;
UBX_NAV_PVT_Payload pvtData;

uint32_t totalBytes = 0;
uint32_t parsedPackets = 0;
uint32_t lastPrintTime = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== KIEM TRA DOC DU LIEU GPS TREN ESP32-S3 ===");
    Serial.printf("[INIT] RX2=GPIO %d | TX2=GPIO %d | Baudrate=%d\n", GPS_RX_PIN, GPS_TX_PIN, GPS_BAUDRATE);
    
    Serial2.begin(GPS_BAUDRATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    Serial.println("[OK] Da mo cong Serial2. Dang cho nhan du lieu...");
}

void loop() {
    // -------------------------------------------------------------
    // CHE DO 1: Doc tho va in ra man hinh dang Hex/Char
    // (Bo comment phan code duoi day neu ban muon xem truc tiep ki tu tho)
    // -------------------------------------------------------------
    
    while (Serial2.available() > 0) {
        char c = Serial2.read();
        Serial.print(c); // Neu la NMEA se in ra chuoi chu nhu $GNGGA...
    }
    return;
    

    // -------------------------------------------------------------
    // CHE DO 2: Bo giai ma nhi phan UBX-NAV-PVT
    // -------------------------------------------------------------
    while (Serial2.available() > 0) {
        uint8_t c = Serial2.read();
        totalBytes++;

        // Ho tro in 20 byte tho dau tien khi boot de xem dang thuc
        if (totalBytes <= 20) {
            Serial.printf("Byte %02d: 0x%02X (%c)\n", totalBytes, c, (c >= 32 && c <= 126) ? c : '.');
        }

        switch (ubxState) {
            case WAIT_SYNC1:
                if (c == 0xB5) {
                    ubxState = WAIT_SYNC2;
                }
                break;
            case WAIT_SYNC2:
                if (c == 0x62) {
                    ubxState = WAIT_CLASS;
                } else {
                    ubxState = WAIT_SYNC1;
                }
                break;
            case WAIT_CLASS:
                ubxClass = c;
                ckA = c; ckB = c;
                ubxState = WAIT_ID;
                break;
            case WAIT_ID:
                ubxID = c;
                ckA += c; ckB += ckA;
                ubxState = WAIT_LEN1;
                break;
            case WAIT_LEN1:
                ubxLen = c;
                ckA += c; ckB += ckA;
                ubxState = WAIT_LEN2;
                break;
            case WAIT_LEN2:
                ubxLen |= (c << 8);
                ckA += c; ckB += ckA;
                
                if (ubxClass == 0x01 && ubxID == 0x07 && ubxLen == 92) {
                    payloadIndex = 0;
                    ubxState = PAYLOAD;
                } else {
                    ubxState = WAIT_SYNC1;
                }
                break;
            case PAYLOAD:
                payloadBuf[payloadIndex++] = c;
                ckA += c; ckB += ckA;
                if (payloadIndex >= 92) {
                    ubxState = CHECK_CKA;
                }
                break;
            case CHECK_CKA:
                if (c == ckA) {
                    ubxState = CHECK_CKB;
                } else {
                    ubxState = WAIT_SYNC1;
                }
                break;
            case CHECK_CKB:
                if (c == ckB) {
                    memcpy(&pvtData, payloadBuf, sizeof(UBX_NAV_PVT_Payload));
                    parsedPackets++;
                }
                ubxState = WAIT_SYNC1;
                break;
        }
    }

    // In bao cao dinh ky moi 2 giay
    uint32_t now = millis();
    if (now - lastPrintTime >= 2000) {
        Serial.println("--------------------------------------------------");
        Serial.printf("[TRAO DOI] Tong so byte nhan ve: %lu bytes\n", totalBytes);
        Serial.printf("[TRAO DOI] So goi UBX giai ma duoc: %lu\n", parsedPackets);
        
        if (parsedPackets > 0) {
            Serial.printf("[KET QUA] Ve tinh (Sats): %d\n", pvtData.numSV);
            Serial.printf("[KET QUA] Trang thai FIX: %d (0:NoFix, 3:3D)\n", pvtData.gpsFix);
            Serial.printf("[KET QUA] Vi do (Lat)   : %.7f\n", pvtData.lat * 1e-7);
            Serial.printf("[KET QUA] Kinh do (Lon)  : %.7f\n", pvtData.lon * 1e-7);
            Serial.printf("[KET QUA] Do cao MSL     : %.2fm\n", pvtData.hMSL / 1000.0f);
        } else {
            Serial.println("[CANH BAO] Chua giai ma duoc goi tin UBX nao! Hay kiem tra bieu do byte thong tin.");
        }
        lastPrintTime = now;
    }
}
