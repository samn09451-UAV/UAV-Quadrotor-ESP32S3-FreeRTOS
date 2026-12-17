// ============================================================
//  TEST_I2C_SCAN — CHƯƠNG TRÌNH QUÉT ĐỊA CHỈ I2C
//  Board: ESP32-S3
//  Mục đích: Tìm chính xác địa chỉ I2C của La Bàn / Cảm biến
//
//  CHÂN KẾT NỐI (Theo Config.h):
//    SDA = GPIO 21
//    SCL = GPIO 36
//    VCC = 5V / 3.3V
//    GND = GND
//
//  SERIAL MONITOR: 115200 baud
// ============================================================

#include <Arduino.h>
#include <Wire.h>

#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 36

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n==============================================");
    Serial.println("   CHƯƠNG TRÌNH QUÉT ĐỊA CHỈ I2C (ESP32-S3)");
    Serial.println("==============================================");
    Serial.printf("Chân I2C sử dụng: SDA = GPIO %d | SCL = GPIO %d\n", I2C_SDA_PIN, I2C_SCL_PIN);
    Serial.println("Mở Serial Monitor ở tốc độ 115200 baud.\n");

    // Khởi tạo I2C với chân SDA=21, SCL=36
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(100000); // 100kHz
}

void loop() {
    byte error, address;
    int nDevices = 0;

    Serial.println("----------------------------------------------");
    Serial.println("Đang quét các địa chỉ I2C (0x01 -> 0x7F)...");

    for (address = 1; address < 127; address++) {
        Wire.beginTransmission(address);
        error = Wire.endTransmission();

        if (error == 0) {
            Serial.printf(" -> [TÌM THẤY] Thiết bị tại địa chỉ HEX: 0x%02X (DEC: %d)", address, address);
            
            // Nhận diện tên cảm biến phổ biến
            if (address == 0x0D) {
                Serial.print(" <--- [Chính xác] QMC5883L (La bàn chuẩn BZ-251)");
            } else if (address == 0x2C) {
                Serial.print(" <--- QMC5883P (La bàn QMC5883P)");
            } else if (address == 0x0E) {
                Serial.print(" <--- IST8310 (La bàn IST)");
            } else if (address == 0x1E) {
                Serial.print(" <--- HMC5883L (La bàn Honeywell)");
            } else if (address == 0x76 || address == 0x77) {
                Serial.print(" <--- BMP388 / BMP280 (Cảm biến áp suất)");
            } else if (address == 0x68 || address == 0x69) {
                Serial.print(" <--- MPU6050 / ICM20602 (Cảm biến IMU)");
            }
            Serial.println();
            nDevices++;
        } else if (error == 4) {
            Serial.printf(" -> [LỖI] Xảy ra lỗi tại địa chỉ: 0x%02X\n", address);
        }
    }

    if (nDevices == 0) {
        Serial.println("\n [KHÔNG TÌM THẤY THIẾT BỊ NÀO!]");
        Serial.println(" Kiếm tra lại:");
        Serial.println("   1. Dây SDA cắm đúng GPIO 21 chưa?");
        Serial.println("   2. Dây SCL cắm đúng GPIO 36 chưa?");
        Serial.println("   3. Module đã được cấp nguồn VCC (5V/3.3V) và GND chưa?");
    } else {
        Serial.printf("\n => Quét xong! Tìm thấy tổng cộng %d thiết bị.\n", nDevices);
    }

    Serial.println("----------------------------------------------");
    Serial.println("Chờ 3 giây để quét lại...\n");
    delay(3000);
}
