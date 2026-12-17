#include <Arduino.h>
#include "../src/sensors/GPS_UBLOX.h"
#include "../src/sensors/GPS_UBLOX.cpp"
#include "../src/config/Config.h"

// ============================================================================
// CHƯƠNG TRÌNH KIỂM TRA THUẦN NHỊ PHÂN UBX (UBX ONLY @ 115200 BAUD)
// ============================================================================

uint32_t lastPrintMs = 0;
uint32_t totalBytesReceived = 0;
uint32_t totalUbxParsed = 0;

void setup() {
    Serial.begin(115200);
    delay(2000);

    Serial.println("\n=======================================================");
    Serial.println("   KIỂM TRA THUẦN NHỊ PHÂN UBX (UBX ONLY @ 115200 BAUD)");
    Serial.println("=======================================================");
    Serial.printf("[TEST] Pin RX: %d | Pin TX: %d | Baudrate: %d\n", GPS_RX_PIN, GPS_TX_PIN, GPS_BAUDRATE);

    // Mở Serial2 đọc trực tiếp luồng UBX nhị phân đã cấu hình sẵn bằng u-center 2
    gps.begin(Serial2, GPS_BAUDRATE, GPS_RX_PIN, GPS_TX_PIN);

    Serial.println("[TEST] Khởi tạo cổng Serial2 115200 baud thành công.");
    Serial.println("[TEST] Đang giải mã trực tiếp bản tin nhị phân UBX-NAV-PVT...\n");
}

void loop() {
    int avail = Serial2.available();
    if (avail > 0) {
        totalBytesReceived += avail;
    }

    // Chỉ đọc và bóc tách gói nhị phân UBX (UBX-NAV-PVT: 0xB5 0x62)
    if (gps.read()) {
        totalUbxParsed++;
    }

    // In thống kê ra Serial Monitor mỗi 1 giây
    if (millis() - lastPrintMs >= 1000) {
        lastPrintMs = millis();

        Serial.println("-------------------------------------------------------");
        Serial.printf("[THỐNG KÊ UBX BINARY] Tổng Bytes: %u bytes | Gói UBX thành công: %u\n", 
                      totalBytesReceived, totalUbxParsed);

        if (totalUbxParsed > 0) {
            Serial.printf("[UBX-NAV-PVT] Vĩ độ (Lat) : %.7f deg\n", gps.getLatitude());
            Serial.printf("[UBX-NAV-PVT] Kinh độ (Lon): %.7f deg\n", gps.getLongitude());
            Serial.printf("[UBX-NAV-PVT] Độ cao MSL  : %.2f m\n", gps.getAltitudeMSL());
            Serial.printf("[UBX-NAV-PVT] Số vệ tinh   : %u sats\n", gps.getNumSV());

            uint8_t fix = gps.getFixType();
            const char* fixStr = (fix == 3) ? "3D FIX (ĐỊNH VỊ TỐT)" : (fix == 2) ? "2D FIX" : "NO FIX (ĐANG CHỜ SÓNG VỆ TINH)";
            Serial.printf("[UBX-NAV-PVT] Trạng thái   : %u (%s)\n", fix, fixStr);
            Serial.printf("[UBX-NAV-PVT] Chỉ số HDOP  : %.2f\n", gps.getHDOP());
            Serial.printf("[UBX-NAV-PVT] Sai số hAcc  : %.2f m\n", gps.getHAcc());
        } else {
            Serial.println("⚠️ [CẢNH BÁO CHỜ NHỊ PHÂN] Đang chờ gói nhị phân UBX-NAV-PVT (0xB5 0x62)...");
        }
    }
}
