#include "Baro_BMP388.h"
#include <math.h>
#include <string.h>

// =============================================================================
// HÀM GIAO TIẾP I2C TẦNG THẤP CHO DRIVER GỐC BOSCH BMP388 (bmp3.c)
// =============================================================================
namespace {
    BMP3_INTF_RET_TYPE bmp3I2cRead(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr) {
        if (intf_ptr == nullptr || reg_data == nullptr || len == 0) return 1;
        uint8_t addr = *(reinterpret_cast<uint8_t*>(intf_ptr));

        Wire.beginTransmission(addr);
        Wire.write(reg_addr);
        if (Wire.endTransmission(false) != 0) {
            return 1;
        }
        size_t got = Wire.requestFrom((uint16_t)addr, (size_t)len, true);
        if (got != (size_t)len) {
            return 1;
        }
        for (uint32_t i = 0; i < len; i++) {
            reg_data[i] = (uint8_t)Wire.read();
        }
        return BMP3_INTF_RET_SUCCESS;
    }

    BMP3_INTF_RET_TYPE bmp3I2cWrite(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr) {
        if (intf_ptr == nullptr || reg_data == nullptr || len == 0) return 1;
        uint8_t addr = *(reinterpret_cast<uint8_t*>(intf_ptr));

        Wire.beginTransmission(addr);
        Wire.write(reg_addr);
        Wire.write(reg_data, (size_t)len);
        if (Wire.endTransmission(true) != 0) {
            return 1;
        }
        return BMP3_INTF_RET_SUCCESS;
    }

    void bmp3DelayUs(uint32_t us, void *intf_ptr) {
        (void)intf_ptr;
        delayMicroseconds(us);
    }
}

Baro_BMP388::Baro_BMP388() {
    memset(&_bmpDev, 0, sizeof(_bmpDev));
    groundPressure = 1013.25f; // Áp suất chuẩn mực nước biển mặc định (hPa)
    _address       = 0x76;
}

// Khởi tạo BMP388 ở chế độ ĐO LIÊN TỤC (BMP3_MODE_NORMAL 50Hz):
//   - Pressure Oversampling 8X + Temp Oversampling 1X (tổng thời gian đo 18.97ms < 20ms chu kỳ 50Hz)
//   - Màng lọc phần cứng IIR Coeff 7 chỉ ghi 1 lần duy nhất (KHÔNG bị reset mỗi chu kỳ như performReading() cũ)
bool Baro_BMP388::init(uint8_t sda_pin, uint8_t scl_pin, uint8_t address) {
    _address = address;

    // 1. Khởi tạo bus I2C tốc độ cao Fast-Mode 400kHz
    Wire.begin(sda_pin, scl_pin);
    Wire.setClock(400000);

    // Kiểm tra sự có mặt vật lý của chip BMP388 trên bus I2C
    Wire.beginTransmission(_address);
    if (Wire.endTransmission(true) != 0) {
        return false;
    }

    // 2. Gắn callback I2C và đọc 21 byte hệ số hiệu chuẩn nhà máy từ NVM của chip
    memset(&_bmpDev, 0, sizeof(_bmpDev));
    _bmpDev.chip_id    = _address;
    _bmpDev.intf       = BMP3_I2C_INTF;
    _bmpDev.intf_ptr   = &_address;
    _bmpDev.read       = &bmp3I2cRead;
    _bmpDev.write      = &bmp3I2cWrite;
    _bmpDev.delay_us   = &bmp3DelayUs;
    _bmpDev.dummy_byte = 0;

    if (bmp3_soft_reset(&_bmpDev) != BMP3_OK) {
        return false;
    }
    if (bmp3_init(&_bmpDev) != BMP3_OK) {
        return false;
    }

    // 3. Cấu hình thông số đo 1 LẦN DUY NHẤT trước khi bật Normal Mode:
    //    - Press 8X (16.55ms) + Temp 1X (2.18ms) + 0.23ms = 18.97ms < 20.0ms (đạt chuẩn ODR 50Hz của Bosch)
    //    - IIR Filter Coeff 7: lọc êm nhiễu gió xoáy cánh quạt và gió tạt ngang ngay trong phần cứng
    _bmpDev.settings.press_en              = BMP3_ENABLE;
    _bmpDev.settings.temp_en               = BMP3_ENABLE;
    _bmpDev.settings.odr_filter.press_os   = BMP3_OVERSAMPLING_8X;
    _bmpDev.settings.odr_filter.temp_os    = BMP3_NO_OVERSAMPLING;
    _bmpDev.settings.odr_filter.iir_filter = BMP3_IIR_FILTER_COEFF_7;
    _bmpDev.settings.odr_filter.odr        = BMP3_ODR_50_HZ;

    uint16_t settings_sel = BMP3_SEL_PRESS_EN | BMP3_SEL_TEMP_EN |
                            BMP3_SEL_PRESS_OS | BMP3_SEL_TEMP_OS |
                            BMP3_SEL_IIR_FILTER | BMP3_SEL_ODR;
    if (bmp3_set_sensor_settings(settings_sel, &_bmpDev) != BMP3_OK) {
        return false;
    }

    // 4. Kích hoạt NORMAL MODE để chip tự động lấy mẫu & tích lũy màng lọc IIR liên tục ở 50Hz
    _bmpDev.settings.op_mode = BMP3_MODE_NORMAL;
    if (bmp3_set_op_mode(&_bmpDev) != BMP3_OK) {
        return false;
    }

    // 5. Chạy rô-đa (Warm-up) 30 mẫu (600ms) cho màng lọc IIR Coeff 7 hội tụ hoàn toàn
    struct bmp3_data data;
    for (int i = 0; i < 30; i++) {
        delay(20);
        bmp3_get_sensor_data(BMP3_PRESS | BMP3_TEMP, &data, &_bmpDev);
    }

    // 6. Lấy trung bình 50 mẫu liên tiếp (1.0 giây) để chốt mốc áp suất mặt đất (Ground Zero)
    double sumHpa = 0.0;
    int validReadings = 0;
    for (int i = 0; i < 50; i++) {
        delay(20);
        if (bmp3_get_sensor_data(BMP3_PRESS | BMP3_TEMP, &data, &_bmpDev) == BMP3_OK &&
            data.pressure > 30000.0 && data.pressure < 125000.0) {
            sumHpa += (data.pressure / 100.0);
            validReadings++;
        }
    }

    if (validReadings > 0) {
        groundPressure = (float)(sumHpa / (double)validReadings);
    } else {
        groundPressure = 1013.25f;
    }

    return true;
}

// Đọc trực tiếp 6 byte thanh ghi dữ liệu mới nhất (0x04..0x09) từ chip đang chạy Normal Mode:
//   - Không ghi lại thanh ghi cấu hình -> Bảo toàn 100% lịch sử màng lọc IIR phần cứng
//   - Không chuyển đổi Sleep/Forced -> Tốn < 0.25ms I2C, 0ms delay_us, không cản trở Core 0
bool Baro_BMP388::readAltitude(float &altitudeOut) {
    struct bmp3_data data;
    if (bmp3_get_sensor_data(BMP3_PRESS | BMP3_TEMP, &data, &_bmpDev) == BMP3_OK) {
        if (data.pressure < 30000.0 || data.pressure > 125000.0) {
            return false;
        }
        float currentPressureHpa = (float)(data.pressure / 100.0);
        altitudeOut = 44330.0f * (1.0f - powf(currentPressureHpa / groundPressure, 0.1903f));
        return true;
    }
    return false;
}