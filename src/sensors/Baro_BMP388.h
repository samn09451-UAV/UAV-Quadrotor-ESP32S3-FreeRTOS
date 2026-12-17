#ifndef BARO_BMP388_H
#define BARO_BMP388_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BMP3XX.h"

// Lớp giao tiếp cảm biến áp suất khí quyển độ chính xác cao BMP388 (Bosch Sensortec)
// Hoạt động ở chế độ ĐO LIÊN TỤC (BMP3_MODE_NORMAL - 50Hz, Press 8X, Temp 1X, IIR Coeff 7):
//   - Cấu hình thanh ghi 1 lần duy nhất lúc khởi động để màng lọc IIR phần cứng hoạt động liên tục 100%
//   - Khi bay chỉ đọc thẳng 6 byte dữ liệu áp suất/nhiệt độ (< 0.25ms I2C, 0ms busy-wait)
class Baro_BMP388 {
private:
    struct bmp3_dev _bmpDev; // Cấu trúc driver gốc chính hãng Bosch Sensortec (từ bmp3.h)
    float groundPressure;    // Áp suất mốc tại mặt đất (hPa) chốt khi khởi động Drone
    uint8_t _address;        // Địa chỉ I2C của cảm biến (0x76 hoặc 0x77)

public:
    Baro_BMP388();

    // Khởi động I2C, kích hoạt Normal Mode 50Hz + lọc phần cứng IIR Coeff 7 và chốt áp suất mặt đất
    bool init(uint8_t sda_pin, uint8_t scl_pin, uint8_t address);

    // Đọc không chặn (non-blocking) độ cao tương đối (m) từ thanh ghi dữ liệu mới nhất của BMP388
    bool readAltitude(float &altitudeOut);
};

#endif // BARO_BMP388_H