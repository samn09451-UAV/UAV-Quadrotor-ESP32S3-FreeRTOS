/*
  Test la bàn QMC5883P (module GPS BZ-251) với ESP32-S3
  TỰ ĐỘNG HIỆU CHUẨN (AUTO-CALIB OFFSET) ĐỂ GÓC HEADING CHẠY TỪ 0 -> 360 ĐỘ

  Giao tiếp: I2C (Address 0x2C)
  Chân kết nối:
    SDA = GPIO 21
    SCL = GPIO 36
*/

#include <Wire.h>

#define I2C_SDA_PIN 21
#define I2C_SCL_PIN 36
#define QMC5883P_ADDR 0x2C

// Địa chỉ thanh ghi QMC5883P
#define REG_XOUT_LSB    0x01
#define REG_STATUS      0x09
#define REG_CONTROL1    0x0A
#define REG_CONTROL2    0x0B

// Biến lưu Min / Max để tự động tìm Offset trung tâm (Hard-Iron Calibration)
int16_t minX = 32767, maxX = -32768;
int16_t minY = 32767, maxY = -32768;

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(QMC5883P_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool qmc5883pInit() {
  Wire.beginTransmission(QMC5883P_ADDR);
  if (Wire.endTransmission() != 0) {
    return false;
  }

  // Soft Reset chip trước
  writeRegister(REG_CONTROL2, 0x80);
  delay(20);

  // Set/Reset Period = 1
  writeRegister(REG_CONTROL2, 0x01);
  delay(10);

  // Control1: OSR=512, Range=12G, ODR=200Hz, Mode=Continuous (0x2D)
  writeRegister(REG_CONTROL1, 0x2D);
  delay(50);
  return true;
}

bool qmc5883pRead(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(QMC5883P_ADDR);
  Wire.write(REG_STATUS);
  Wire.endTransmission(false);
  Wire.requestFrom((int)QMC5883P_ADDR, 1);
  if (Wire.available() < 1) return false;
  uint8_t status = Wire.read();
  if (!(status & 0x01)) return false; // Chờ DRDY

  Wire.beginTransmission(QMC5883P_ADDR);
  Wire.write(REG_XOUT_LSB);
  Wire.endTransmission(false);
  Wire.requestFrom((int)QMC5883P_ADDR, 6);
  if (Wire.available() < 6) return false;

  uint8_t xl = Wire.read();
  uint8_t xh = Wire.read();
  uint8_t yl = Wire.read();
  uint8_t yh = Wire.read();
  uint8_t zl = Wire.read();
  uint8_t zh = Wire.read();

  x = (int16_t)((xh << 8) | xl);
  y = (int16_t)((yh << 8) | yl);
  z = (int16_t)((zh << 8) | zl);
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== TEST LA BÀN QMC5883P (BZ-251) - AUTO CALIB OFFSET ===");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);

  if (!qmc5883pInit()) {
    Serial.println("[LỖI] Không tìm thấy QMC5883P tại 0x2C! Kiểm tra dây cắm SDA/SCL.");
    while (1) delay(1000);
  }

  Serial.println("[OK] Khởi tạo QMC5883P thành công!");
  Serial.println("\n👉 HƯỚNG DẪN QUAN TRỌNG:");
  Serial.println("   Hãy cầm module và XOAY TRÒN NẰM NGANG 360 ĐỘ vài vòng!");
  Serial.println("   Code sẽ tự động dò Offset để đưa Heading xoay chuẩn 0 -> 360 deg.\n");
  delay(2000);
}

void loop() {
  int16_t x, y, z;
  if (qmc5883pRead(x, y, z)) {
    // 1. Tự động cập nhật giá trị Cực đại (Max) & Cực tiểu (Min) khi bạn xoay la bàn
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;

    // 2. Tính Offset trung tâm (Hard-iron offset)
    float offX = (float)(maxX + minX) / 2.0f;
    float offY = (float)(maxY + minY) / 2.0f;

    // 3. Trừ Offset để đưa gốc tọa độ về tâm (0,0)
    float xf = (float)x - offX;
    float yf = (float)y - offY;

    // 4. Tính góc Heading thực tế sau khi đã khử lệch tâm
    float heading = atan2f(yf, xf) * 180.0f / M_PI;
    if (heading < 0) heading += 360.0f;

    // In kết quả
    Serial.printf("Raw X:%5d Y:%5d | Offsets [X:%5.0f Y:%5.0f] | CalibX:%5.0f CalibY:%5.0f | Heading: %6.1f deg\n",
                  x, y, offX, offY, xf, yf, heading);
  } else {
    Serial.println("Đang chờ dữ liệu mới từ QMC5883P...");
  }
  delay(150);
}
