#include "ICM20602.h"
#include "../drivers/EspNowManager.h"

// Hiện thực hóa giao tiếp bus SPI tốc độ cao 10MHz và thuật toán quy đổi dữ liệu thô của IMU 6 trục ICM-20602.

// Constructor khởi tạo chân Chip Select (CS) và gán giá trị Bias ban đầu bằng 0.
ICM20602::ICM20602(uint8_t csPin) : _csPin(csPin) {
    _gyroBiasX = 0.0f; _gyroBiasY = 0.0f; _gyroBiasZ = 0.0f;
    _accelBiasX = 0.0f; _accelBiasY = 0.0f; _accelBiasZ = 0.0f;
    _angles = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    _lastTime = micros();
}

// Khởi động cảm biến ICM-20602 trên bus SPI: Vô hiệu hóa giao diện I2C, kích hoạt xung nhịp PLL Gyro, 
// cài dải đo ±2000dps / ±8g và bật bộ lọc phần cứng DLPF 176Hz.
bool ICM20602::begin() {
    pinMode(_csPin, OUTPUT);
    digitalWrite(_csPin, HIGH); // Mặc định chân CS kéo lên HIGH (Không chọn thiết bị)

    // 1. Reset toàn bộ thanh ghi phần cứng của ICM-20602 về mặc định (Bit 7 DEVICE_RESET)
    writeRegister(REG_PWR_MGMT_1, 0x80);
    delay(100);

    // 2. Vô hiệu hóa hoàn toàn giao diện I2C để cố định chế độ bus SPI chống nhiễu
    writeRegister(REG_I2C_IF, 0x40);

    // 3. Đánh thức chip khỏi chế độ Sleep và chọn nguồn xung nhịp PLL Gyro X ổn định cao (CLKSEL = 1)
    writeRegister(REG_PWR_MGMT_1, 0x01);
    delay(10);

    // 4. Kiểm tra mã nhận dạng Chip ID trong thanh ghi WHO_AM_I (Mặc định ICM-20602 là 0x12)
    uint8_t whoAmI = readRegister(REG_WHO_AM_I);
    if (whoAmI != 0x12) {
        Serial.printf("[ICM20602] ERROR: Sai WHO_AM_I! Doc duoc: 0x%02X (Kỳ vọng: 0x12)\n", whoAmI);
        return false;
    }

    // 5. Cài đặt dải đo tiêu chuẩn cho Quadcopter: Gyroscope ±2000dps và Accelerometer ±8g
    setGyroScale(GYRO_SCALE_2000DPS);
    setAccelScale(ACCEL_SCALE_8G);

    // 6. Cấu hình bộ lọc phần cứng DLPF (Digital Low-Pass Filter): 
    // DLPF Gyro = 176Hz (Bandwidth), DLPF Accel = 99Hz. Tần số lấy mẫu nội bộ 1000Hz (1ms)
    writeRegister(REG_CONFIG, 0x01);         // Gyro DLPF = 176Hz, delay 1.9ms
    writeRegister(REG_ACCEL_CONFIG_2, 0x02); // Accel DLPF = 99Hz, delay 2.88ms
    writeRegister(REG_SMPLRT_DIV, 0x00);     // Sample Rate Divider = 0 (1000Hz Output Rate)

    return true;
}

// Đặt dải đo vận tốc góc cho Gyroscope và cập nhật hệ số quy đổi LSB/dps
void ICM20602::setGyroScale(GyroScale scale) {
    writeRegister(REG_GYRO_CONFIG, scale);
    updateResolutions(scale, (AccelScale)readRegister(REG_ACCEL_CONFIG));
}

// Đặt dải đo gia tốc cho Accelerometer và cập nhật hệ số quy đổi LSB/g
void ICM20602::setAccelScale(AccelScale scale) {
    writeRegister(REG_ACCEL_CONFIG, scale);
    updateResolutions((GyroScale)readRegister(REG_GYRO_CONFIG), scale);
}

// Cập nhật hệ số quy đổi từ số nguyên thô ADC (16-bit signed) sang đơn vị chuẩn SI
void ICM20602::updateResolutions(GyroScale gScale, AccelScale aScale) {
    switch (gScale) {
        case GYRO_SCALE_250DPS:  _gyroRes = 250.0f / 32768.0f; break;
        case GYRO_SCALE_500DPS:  _gyroRes = 500.0f / 32768.0f; break;
        case GYRO_SCALE_1000DPS: _gyroRes = 1000.0f / 32768.0f; break;
        case GYRO_SCALE_2000DPS: _gyroRes = 2000.0f / 32768.0f; break;
    }

    switch (aScale) {
        case ACCEL_SCALE_2G:  _accelRes = 2.0f / 32768.0f; break;
        case ACCEL_SCALE_4G:  _accelRes = 4.0f / 32768.0f; break;
        case ACCEL_SCALE_8G:  _accelRes = 8.0f / 32768.0f; break;
        case ACCEL_SCALE_16G: _accelRes = 16.0f / 32768.0f; break;
    }
}

// Đọc liên tục 14 Bytes qua bus SPI trong 1 giao dịch đơn (Burst Read 10MHz).
// Đọc liên tục: AccelX(2B), AccelY(2B), AccelZ(2B), Temp(2B), GyroX(2B), GyroY(2B), GyroZ(2B).
ICM20602_Data ICM20602::readAll() {
    uint8_t buffer[14];
    readRegisters(REG_ACCEL_XOUT_H, 14, buffer);

    // Ghép 2 byte thành số nguyên 16-bit có dấu (Big-Endian)
    int16_t rawAccelX = (int16_t)((buffer[0] << 8) | buffer[1]);
    int16_t rawAccelY = (int16_t)((buffer[2] << 8) | buffer[3]);
    int16_t rawAccelZ = (int16_t)((buffer[4] << 8) | buffer[5]);
    int16_t rawTemp   = (int16_t)((buffer[6] << 8) | buffer[7]);
    int16_t rawGyroX  = (int16_t)((buffer[8] << 8) | buffer[9]);
    int16_t rawGyroY  = (int16_t)((buffer[10] << 8) | buffer[11]);
    int16_t rawGyroZ  = (int16_t)((buffer[12] << 8) | buffer[13]);

    ICM20602_Data data;

    // 1. Quy đổi Gia tốc thô sang đơn vị g (trừ đi Bias hiệu chuẩn)
    data.accelX = (rawAccelX * _accelRes) - _accelBiasX;
    data.accelY = (rawAccelY * _accelRes) - _accelBiasY;
    data.accelZ = (rawAccelZ * _accelRes) - _accelBiasZ;

    // 2. Quy đổi Vận tốc góc thô sang đơn vị độ/giây deg/s (trừ đi Bias hiệu chuẩn)
    data.gyroX = (rawGyroX * _gyroRes) - _gyroBiasX;
    data.gyroY = (rawGyroY * _gyroRes) - _gyroBiasY;
    data.gyroZ = -(rawGyroZ * _gyroRes) - _gyroBiasZ; // Đảo dấu phần cứng để xoay Phải (CW) = Dương (+), sau đó trừ Bias đã học

    // 3. Quy đổi Nhiệt độ thô sang độ C theo công thức tài liệu ICM-20602 Datasheet
    data.temperature = ((float)rawTemp / 326.8f) + 25.0f;

    return data;
}

// Tính toán các góc nghiêng thô tĩnh Roll/Pitch từ gia tốc kế bằng hàm atan2f.
ICM20602_Angles ICM20602::RawAngles(ICM20602_Data data) {
    _angles.accelRoll = atan2f(data.accelY, sqrtf(data.accelX * data.accelX + data.accelZ * data.accelZ)) * (180.0f / M_PI);
    _angles.accelPitch = atan2f(-data.accelX, sqrtf(data.accelY * data.accelY + data.accelZ * data.accelZ)) * (180.0f / M_PI);

    uint32_t now = micros();
    float dt = (now - _lastTime) / 1000000.0f; // Tính chu kỳ dt (giây)
    _lastTime = now;

    if (dt > 0.05f || dt <= 0.0f) dt = 0.001f; // Bảo vệ dt nếu bị gián đoạn

    _angles.gyroRoll  += data.gyroX * dt;
    _angles.gyroPitch += data.gyroY * dt;
    _angles.gyroYaw   += data.gyroZ * dt;

    return _angles;
}

// Hiệu chuẩn tĩnh Gyroscope: Lấy mẫu 3000 mẫu khi drone đứng yên trên mặt phẳng tĩnh
// Tích hợp thuật toán kiểm tra bất động (Stillness Check chuẩn ArduPilot, Delta <= 4.0 deg/s)
void ICM20602::calibrateGyro(int samples) {
    const int totalSamples = samples; // Mặc định 3000 mẫu
    const uint32_t maxWaitMs = 15000; // Timeout an toàn 15 giây chống treo chip
    uint32_t startCalibMs = millis();

    int collected = 0;
    float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;
    float maxGX = -1000.0f, minGX = 1000.0f;
    float maxGY = -1000.0f, minGY = 1000.0f;
    float maxGZ = -1000.0f, minGZ = 1000.0f;

    _gyroBiasX = 0.0f; _gyroBiasY = 0.0f; _gyroBiasZ = 0.0f;

    Serial.printf("[ICM20602] Dang cho drone dung yen de Calib Gyro (Stillness Check, %d mau)...\n", totalSamples);

    while (collected < totalSamples) {
        // Kiểm tra timeout an toàn chống treo khởi động
        if (millis() - startCalibMs > maxWaitMs) {
            Serial.println("[ICM20602] CANH BAO: Qua thoi gian cho dung yen! Tu dong chot Bias de khoi dong.");
            break;
        }

        ICM20602_Data data = readAll();

        // Cập nhật Min / Max liên tục
        if (data.gyroX > maxGX) maxGX = data.gyroX; if (data.gyroX < minGX) minGX = data.gyroX;
        if (data.gyroY > maxGY) maxGY = data.gyroY; if (data.gyroY < minGY) minGY = data.gyroY;
        if (data.gyroZ > maxGZ) maxGZ = data.gyroZ; if (data.gyroZ < minGZ) minGZ = data.gyroZ;

        sumX += data.gyroX;
        sumY += data.gyroY;
        sumZ += data.gyroZ;
        collected++;

        // Kiểm tra độ rung lắc sau mỗi 200 mẫu
        if (collected % 200 == 0) {
            float deltaX = maxGX - minGX;
            float deltaY = maxGY - minGY;
            float deltaZ = maxGZ - minGZ;

            // Nếu rung lắc vượt quá 4.0 deg/s (có chuyển động tay hoặc gió giật mạnh)
            if (deltaX > 4.0f || deltaY > 4.0f || deltaZ > 4.0f) {
                collected = 0;
                sumX = sumY = sumZ = 0.0f;
                maxGX = -1000.0f; minGX = 1000.0f;
                maxGY = -1000.0f; minGY = 1000.0f;
                maxGZ = -1000.0f; minGZ = 1000.0f;

                Serial.println("[ICM20602] Phat hien rung lac! Vui long giu yen drone de Calib Gyro...");
                espNetwork.sendGCSMessage(1, "Calib Gyro: Phat hien rung lac! Vui long giu yen drone...");
                delay(100);
                continue;
            }
        }
        delayMicroseconds(1000); // Tần số 1000Hz (1ms)
    }

    if (collected > 0) {
        _gyroBiasX = sumX / (float)collected;
        _gyroBiasY = sumY / (float)collected;
        _gyroBiasZ = sumZ / (float)collected;
    }

    Serial.printf("[ICM20602] Calib Gyro OK! Bias: X=%.4f | Y=%.4f | Z=%.4f (deg/s) [%d mau]\n",
                  _gyroBiasX, _gyroBiasY, _gyroBiasZ, collected);
}

// Hiệu chuẩn tĩnh Accelerometer Level Calibration: Lấy mẫu 5000 mẫu khi drone nằm phẳng thăng bằng
// để trừ đi sai số nghiêng vật lý của cảm biến trên khung máy bay, đưa AccelX=0g, AccelY=0g, AccelZ=1.0g.
void ICM20602::calibrateAccel(int samples) {
    float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;

    _accelBiasX = 0.0f; _accelBiasY = 0.0f; _accelBiasZ = 0.0f;

    for (int i = 0; i < samples; i++) {
        ICM20602_Data data = readAll();
        sumX += data.accelX;
        sumY += data.accelY;
        sumZ += (data.accelZ - 1.0f); // Trừ đi 1g trọng lực thẳng đứng
        delayMicroseconds(1000);
    }

    _accelBiasX = sumX / samples;
    _accelBiasY = sumY / samples;
    _accelBiasZ = sumZ / samples;

    Serial.printf("[ICM20602] Calib Accel OK! Bias: X=%.4f | Y=%.4f | Z=%.4f (g)\n", _accelBiasX, _accelBiasY, _accelBiasZ);
}

void ICM20602::setAccelBias(float x, float y, float z) { _accelBiasX = x; _accelBiasY = y; _accelBiasZ = z; }
void ICM20602::getAccelBias(float &x, float &y, float &z) { x = _accelBiasX; y = _accelBiasY; z = _accelBiasZ; }

void ICM20602::setGyroBias(float x, float y, float z) { _gyroBiasX = x; _gyroBiasY = y; _gyroBiasZ = z; }
void ICM20602::getGyroBias(float &x, float &y, float &z) { x = _gyroBiasX; y = _gyroBiasY; z = _gyroBiasZ; }

void ICM20602::writeRegister(uint8_t reg, uint8_t data) {
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0)); 
    digitalWrite(_csPin, LOW);
    SPI.transfer(reg & 0x7F); 
    SPI.transfer(data);
    digitalWrite(_csPin, HIGH);
    SPI.endTransaction();
}

uint8_t ICM20602::readRegister(uint8_t reg) {
    uint8_t data = 0;
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
    digitalWrite(_csPin, LOW);
    SPI.transfer(reg | 0x80); 
    data = SPI.transfer(0x00);
    digitalWrite(_csPin, HIGH);
    SPI.endTransaction();
    return data;
}

void ICM20602::readRegisters(uint8_t reg, uint8_t count, uint8_t* dest) {
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE0));
    digitalWrite(_csPin, LOW);
    SPI.transfer(reg | 0x80); 
    for (uint8_t i = 0; i < count; i++) {
        dest[i] = SPI.transfer(0x00);
    }
    digitalWrite(_csPin, HIGH);
    SPI.endTransaction();
}