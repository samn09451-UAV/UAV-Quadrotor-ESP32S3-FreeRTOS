/*
 * Test_GPS_C3.ino
 * Chuong trinh mau doc du lieu nhan phan UBX (NAV-PVT) tu GPS GEP-M1025 su dung ESP32-C3.
 * 
 * Dau noi hardware tren ESP32-C3:
 * - GPS TX  ->  ESP32-C3 GPIO 20 (RX1)
 * - GPS RX  ->  ESP32-S3 GPIO 21 (TX1)
 * - GPS 5V  ->  5V nguon sach
 * - GPS GND ->  GND
 * 
 * Luu y quan trong cho ESP32-C3:
 * - ESP32-C3 chi co 2 UART phan cung: Serial (UART0) va Serial1 (UART1). Khong co Serial2 nhu ESP32-S3.
 * - GPIO 20 va 21 la chan RX/TX mac dinh cua UART0. De dung 2 chan nay doc GPS va van in log qua USB debug duoc,
 *   ban can dam bao trong Arduino IDE da BAT tuy chon:
 *   --> Tools -> USB CDC On Boot -> "Enabled" (De Serial in qua cong USB ao cua chip).
 */

#include <Arduino.h>

// --- Cau hinh chan UART1 cho GPS tren ESP32-C3 ---
#define GPS_RX_PIN 20
#define GPS_TX_PIN 21
#define GPS_BAUDRATE 115200  // Mac dinh cua GEP-M1025.

// --- Dinh nghia trang thai cho State Machine UBX ---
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

// --- Struct lay du lieu tu goi UBX-NAV-PVT (92 bytes payload) ---
#pragma pack(push, 1)
struct UBX_NAV_PVT_Payload {
    uint32_t iTOW;          // Thoi gian he thong GPS (ms)
    uint16_t year;          // Nam (UTC)
    uint8_t  month;         // Thang (UTC)
    uint8_t  day;           // Ngay (UTC)
    uint8_t  hour;          // Gio (UTC)
    uint8_t  min;           // Phut (UTC)
    uint8_t  sec;           // Giay (UTC)
    uint8_t  valid;         // Co hieu luc thoi gian
    uint32_t tAcc;          // Uoc luong sai so thoi gian (ns)
    int32_t  nano;          // Phan le giay (ns)
    uint8_t  gpsFix;        // Loai Fix (0: No Fix, 2: 2D-Fix, 3: 3D-Fix, 4: GNSS+Dead Reckoning)
    uint8_t  flags;         // Co trang thai dinh vi
    uint8_t  flags2;        
    uint8_t  numSV;         // So luong ve tinh su dung de dinh vi
    int32_t  lon;           // Kinh do (1e-7 deg)
    int32_t  lat;           // Vi do (1e-7 deg)
    int32_t  height;        // Do cao so voi Ellipsoid (mm)
    int32_t  hMSL;          // Do cao so voi muc nuoc bien trung binh MSL (mm)
    uint32_t hAcc;          // Sai so mat phang ngang (mm)
    uint32_t vAcc;          // Sai so chieu doc (mm)
    int32_t  velN;          // Van toc huong Bac NED (mm/s)
    int32_t  velE;          // Van toc huong Dong NED (mm/s)
    int32_t  velD;          // Van toc huong Xuong NED (mm/s)
    int32_t  gSpeed;        // Toc do di chuyen mat dat 2D (mm/s)
    int32_t  headMot;       // Huong di chuyen (1e-5 deg)
    uint32_t sAcc;          // Sai so van toc (mm/s)
    uint32_t headAcc;       // Sai so huong di chuyen (1e-5 deg)
    uint16_t pDOP;          // Chi so phan bo hinh hoc vi tri DOP (0.01)
    uint8_t  reserved1[6];  
    int32_t  headVeh;       // Huong cua drone (1e-5 deg)
    int32_t  magDec;        // Do lech tu thien (1e-5 deg)
    uint16_t magAcc;        // Sai so do lech tu thien
};
#pragma pack(pop)

// --- Cac bien toan cuc phuc vu parser ---
UBXState ubxState = WAIT_SYNC1;
uint8_t ubxClass = 0;
uint8_t ubxID = 0;
uint16_t ubxLen = 0;
uint16_t payloadIndex = 0;
uint8_t payloadBuf[128]; // Buffer luu payload
uint8_t ckA = 0, ckB = 0;

UBX_NAV_PVT_Payload pvtData;
bool newGPSDataAvailable = false;

// Bien dem debug
uint32_t totalBytesReceived = 0;
uint32_t lastDebugTime = 0;

// Ham parse du lieu tu dong doc tu Serial1
void parseUBX() {
    while (Serial1.available() > 0) {
        uint8_t c = Serial1.read();
        totalBytesReceived++;
        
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
                ckA = c;
                ckB = c;
                ubxState = WAIT_ID;
                break;
                
            case WAIT_ID:
                ubxID = c;
                ckA += c;
                ckB += ckA;
                ubxState = WAIT_LEN1;
                break;
                
            case WAIT_LEN1:
                ubxLen = c;
                ckA += c;
                ckB += ckA;
                ubxState = WAIT_LEN2;
                break;
                
            case WAIT_LEN2:
                ubxLen |= (c << 8);
                ckA += c;
                ckB += ckA;
                
                // IN DEBUG: Da tim thay goi tin bat ky hop le sync u-blox
                Serial.printf("[DEBUG] Match Sync! Class=0x%02X, ID=0x%02X, Len=%d\n", ubxClass, ubxID, ubxLen);

                // Kiem tra xem co dung la goi NAV-PVT va co chieu dai hop le khong
                if (ubxClass == 0x01 && ubxID == 0x07 && ubxLen == 92) {
                    payloadIndex = 0;
                    ubxState = PAYLOAD;
                    Serial.println("[DEBUG] Dung la goi NAV-PVT, dang doc Payload...");
                } else {
                    // Khong phai goi ta quan tam, in log va reset
                    Serial.printf("[DEBUG] Bo qua goi nay (Khong phai NAV-PVT hoac sai do dai)\n");
                    ubxState = WAIT_SYNC1;
                }
                break;
                
            case PAYLOAD:
                payloadBuf[payloadIndex++] = c;
                ckA += c;
                ckB += ckA;
                
                if (payloadIndex >= 92) {
                    ubxState = CHECK_CKA;
                }
                break;
                
            case CHECK_CKA:
                if (c == ckA) {
                    ubxState = CHECK_CKB;
                } else {
                    Serial.printf("[DEBUG] LOI CHECKSUM A: Expected 0x%02X, Got 0x%02X\n", ckA, c);
                    ubxState = WAIT_SYNC1;
                }
                break;
                
            case CHECK_CKB:
                if (c == ckB) {
                    // Checksum dung! Copy du lieu vao struct pvtData
                    memcpy(&pvtData, payloadBuf, sizeof(UBX_NAV_PVT_Payload));
                    newGPSDataAvailable = true;
                    Serial.println("[DEBUG] Checksum OK! Cap nhat du lieu GPS thanh cong.");
                } else {
                    Serial.printf("[DEBUG] LOI CHECKSUM B: Expected 0x%02X, Got 0x%02X\n", ckB, c);
                }
                ubxState = WAIT_SYNC1; // Reset
                break;
        }
    }

    // In thong ke giup chan doan neu khong co gi chay
    if (millis() - lastDebugTime > 2000) {
        lastDebugTime = millis();
        if (totalBytesReceived == 0) {
            Serial.println("[WARN] Hoan toan KHONG NHAN DUOC BYTE NAO tu GPS! Hay kiem tra day RX/TX va nguon.");
        } else {
            Serial.printf("[INFO] Dang nhan du lieu thong suon. Tong so byte nhan duoc: %d\n", totalBytesReceived);
        }
    }
}

void setup() {
    // Khoi tao cong Serial USB de debug in ra man hinh may tinh
    Serial.begin(115200);
    delay(2000); // Cho lau hon 1 chut cho mach CDC nhan dien tren PC
    Serial.println("\n=== KHOI DONG BO THU NGHIEM GPS UBX TREN ESP32-C3 ===");

    // Khoi tao Serial1 ket noi voi GPS qua GPIO 20 (RX) va 21 (TX)
    Serial1.begin(GPS_BAUDRATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    Serial.printf("[INIT] Serial1 (GPS) bat dau o baudrate %d, RX=Pin %d, TX=Pin %d\n", GPS_BAUDRATE, GPS_RX_PIN, GPS_TX_PIN);
    Serial.println("[INFO] Hay dam bao ban da bat 'USB CDC On Boot' trong Tools neu khong thay log in ra.");
}

void loop() {
    // Goi ham parse du lieu tu buffer cua Serial1
    parseUBX();

    // Neu co du lieu moi tu GPS, in ra man hinh
    if (newGPSDataAvailable) {
        newGPSDataAvailable = false;
        
        // Chuyen doi tu so nguyen sang cac don vi tieu chuan
        double latitude = pvtData.lat * 1e-7;        // 1e-7 deg -> do
        double longitude = pvtData.lon * 1e-7;      // 1e-7 deg -> do
        float altitudeMSL = pvtData.hMSL / 1000.0f; // mm -> met
        float horizontalAcc = pvtData.hAcc / 1000.0f; // mm -> met
        float speed2D = pvtData.gSpeed / 1000.0f;     // mm/s -> m/s
        float pdop = pvtData.pDOP / 100.0f;          // 0.01 -> DOP don thuan
        
        // In thong tin ra Serial Monitor
        Serial.println("----------------------------------------");
        Serial.printf("UTC Time : %02d:%02d:%02d.%03d\n", pvtData.hour, pvtData.min, pvtData.sec, pvtData.nano / 1000000);
        
        // Hien thi loai GPS Fix
        String fixType = "No Fix";
        if (pvtData.gpsFix == 2) fixType = "2D-Fix";
        else if (pvtData.gpsFix == 3) fixType = "3D-Fix";
        else if (pvtData.gpsFix == 4) fixType = "GNSS + Dead Reckoning";
        Serial.printf("Fix Mode : %s\n", fixType.c_str());
        
        Serial.printf("Ve tinh  : %d ve tinh\n", pvtData.numSV);
        Serial.printf("Vi do     : %.7f deg\n", latitude);
        Serial.printf("Kinh do    : %.7f deg\n", longitude);
        Serial.printf("Do cao MSL: %.3f m\n", altitudeMSL);
        Serial.printf("Sai so 2D : %.3f m (HDOP/PDOP: %.2f)\n", horizontalAcc, pdop);
        Serial.printf("Van toc 2D: %.3f m/s (%.2f km/h)\n", speed2D, speed2D * 3.6f);
    }
}
