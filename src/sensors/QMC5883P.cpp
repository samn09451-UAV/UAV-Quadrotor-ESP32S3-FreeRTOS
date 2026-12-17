#include "QMC5883P.h"
#include "../config/Config.h" // Nạp giá trị hiệu chuẩn mặc định từ Config.h

// Hiện thực hóa các hàm đọc dữ liệu la bàn QMC5883P, thuật toán hiệu chuẩn 3D và chiếu lượng giác bù nghiêng.

// Constructor khởi tạo cài đặt thông số mặc định cho La bàn QMC5883P.
// Thiết lập dải đo ±12 Gauss, 200Hz, OSR 512 và nạp các hằng số hiệu chuẩn từ Config.h.
QMC5883P::QMC5883P() {
    _address = 0x2C;
    _ctrl1RegVal = 0x2D; // Mặc định: OSR 512, Range ±12G, ODR 200Hz, Continuous Mode (0x01)

    _autoMinX = 32767; _autoMaxX = -32768; //
    _autoMinY = 32767; _autoMaxY = -32768;
    _autoMinZ = 32767; _autoMaxZ = -32768;

    // Nạp giá trị Offset hiệu chuẩn mặc định từ file cấu hình Config.h nếu có
#ifdef MAG_OFFSET_X
    _offsetX = MAG_OFFSET_X;
    _offsetY = MAG_OFFSET_Y;
    _offsetZ = MAG_OFFSET_Z;
#else
    _offsetX = 0.0f;
    _offsetY = 0.0f;
    _offsetZ = 0.0f;
#endif

#ifdef MAG_SCALE_X
    _scaleX = MAG_SCALE_X;
    _scaleY = MAG_SCALE_Y;
    _scaleZ = MAG_SCALE_Z;
#else
    _scaleX = 1.0f;
    _scaleY = 1.0f;
    _scaleZ = 1.0f;
#endif

    // Ánh xạ hướng trục vật lý: Đọc chẩn đoán từ mag_axis_diagnostic.ino
    // Cảm biến QMC5883P trên nấm GPS cần hoán đổi trục X/Y và đảo dấu để khớp chuẩn Trái Đất (NED: Forward/Right/Down)
#ifdef MAG_AXIS_SWAP_XY
    _swapXY    = MAG_AXIS_SWAP_XY;
    _axisSignX = MAG_AXIS_SIGN_X;
    _axisSignY = MAG_AXIS_SIGN_Y;
    _axisSignZ = MAG_AXIS_SIGN_Z;
#else
    _swapXY    = false; // Module BZ-251: Trục X = Tiến, Trục Y = Phải (không hoán đổi)
    _axisSignX = 1.0f;  // Dấu dương +1.0
    _axisSignY = 1.0f;  // Dấu dương +1.0
    _axisSignZ = 1.0f;
#endif
}

// Khởi động bus I2C ở tốc độ 400kHz, kiểm tra kết nối với QMC5883P và ghi các thanh ghi CTRL1/CTRL2.
bool QMC5883P::begin(uint8_t sdaPin, uint8_t sclPin, uint8_t address) {
    _address = address;
    
    // 1. Khởi động giao tiếp bus I2C tốc độ cao Fast-Mode 400kHz
    Wire.begin(sdaPin, sclPin);
    Wire.setClock(400000); 
    
    // 2. Thử gửi tín hiệu xem cảm biến có phản hồi ACK không
    Wire.beginTransmission(_address);
    if (Wire.endTransmission() != 0) {
        return false; // Không thấy cảm biến tại địa chỉ I2C 0x2C
    }

    // 3. Cấu hình thanh ghi CTRL2 (Reset mềm và thiết lập chu kỳ Set/Reset Period = 1 để xả từ dư tích lũy)
    writeRegister(REG_MAG_CTRL2, 0x01);
    delay(10);
    
    // 4. Ghi cấu hình hoạt động chính vào thanh ghi CTRL1 (Range ±12G, ODR 200Hz, OSR 512, Continuous Mode)
    writeRegister(REG_MAG_CTRL1, _ctrl1RegVal);
    
    return true;
}

// Thay đổi các tham số hoạt động của cảm biến trực tiếp (Oversampling, Range, ODR).
void QMC5883P::setConfig(MagOSR osr, MagRange range, MagODR odr) {
    // 2 bit cuối [1:0] = 0x01 duy trì chế độ đo liên tục (Continuous Measurement Mode)
    _ctrl1RegVal = (uint8_t)osr | (uint8_t)range | (uint8_t)odr | 0x01;
    writeRegister(REG_MAG_CTRL1, _ctrl1RegVal);
}

// Cập nhật trực tiếp bộ hệ số hiệu chuẩn Hard-iron (Offsets) và Soft-iron (Scales)
void QMC5883P::setCalibration(float offsetX, float offsetY, float offsetZ, float scaleX, float scaleY, float scaleZ) {
    _offsetX = offsetX; _offsetY = offsetY; _offsetZ = offsetZ;
    _scaleX = scaleX;   _scaleY = scaleY;   _scaleZ = scaleZ;
}

// Đọc bộ hệ số hiệu chuẩn hiện tại
void QMC5883P::getCalibration(float &offsetX, float &offsetY, float &offsetZ, float &scaleX, float &scaleY, float &scaleZ) {
    offsetX = _offsetX; offsetY = _offsetY; offsetZ = _offsetZ;
    scaleX = _scaleX;   scaleY = _scaleY;   scaleZ = _scaleZ;
}

// Đọc 6 byte dữ liệu từ trường thô (Raw) từ các thanh ghi 0x01 đến 0x06 qua bus I2C.
QMC5883P_RawData QMC5883P::readRaw() {
    QMC5883P_RawData rawData = {0, 0, 0};
    uint8_t buffer[6];
    
    // Đọc liên tiếp 6 byte dữ liệu (X_L, X_H, Y_L, Y_H, Z_L, Z_H)
    readRegisters(REG_MAG_XOUT_L, 6, buffer);
    
    // Ghép 2 byte thành số nguyên 16-bit có dấu (Little-Endian)
    rawData.x = (int16_t)(buffer[0] | (buffer[1] << 8));
    rawData.y = (int16_t)(buffer[2] | (buffer[3] << 8));
    rawData.z = (int16_t)(buffer[4] | (buffer[5] << 8));
    
    return rawData;
}

// Đọc dữ liệu từ trường thô, áp dụng công thức hiệu chuẩn Hard-iron/Soft-iron 
// và thực hiện ánh xạ hoán đổi trục (Axis Remapping) khớp với khung máy bay.
QMC5883P_Data QMC5883P::readCalibrated() {
    QMC5883P_RawData raw = readRaw();
    QMC5883P_Data cal = {0.0f, 0.0f, 0.0f, false};

    // Bảo vệ mất kết nối I2C: Nếu cả 3 trục đều bằng 0 -> Từ chối mẫu để không trừ offset sinh ra góc Yaw giả cố định!
    if (raw.x == 0 && raw.y == 0 && raw.z == 0) {
        return cal;
    }
    
    // Tự động cập nhật Min / Max khi xoay la bàn (giống file test Test_BZ251_Compass.ino)
    if (raw.x < _autoMinX) _autoMinX = raw.x;
    if (raw.x > _autoMaxX) _autoMaxX = raw.x;
    if (raw.y < _autoMinY) _autoMinY = raw.y;
    if (raw.y > _autoMaxY) _autoMaxY = raw.y;
    if (raw.z < _autoMinZ) _autoMinZ = raw.z;
    if (raw.z > _autoMaxZ) _autoMaxZ = raw.z;

    float effOffsetX = _offsetX;
    float effOffsetY = _offsetY;
    float effOffsetZ = _offsetZ;
    float effScaleX  = _scaleX;  // Scale bắt đầu bằng giá trị calib Flash
    float effScaleY  = _scaleY;
    float effScaleZ  = _scaleZ;

    // ── Fallback khi chưa có calib Flash (offsets = 0) ──
    // Dùng Auto-MinMax để ước lượng cả offset VÀ scale tạm thời
    // (Trước đây chỉ tính offset, bỏ qua scale → soft-iron correction = 0)
    if (effOffsetX == 0.0f && effOffsetY == 0.0f &&
        _autoMaxX > _autoMinX && _autoMaxY > _autoMinY) {

        // Tính Hard-iron offset tạm (tâm ellipsoid đo được)
        effOffsetX = (float)(_autoMaxX + _autoMinX) / 2.0f;
        effOffsetY = (float)(_autoMaxY + _autoMinY) / 2.0f;
        effOffsetZ = (float)(_autoMaxZ + _autoMinZ) / 2.0f;

        // Tính Soft-iron scale tạm (chuẩn hóa về hình cầu)
        float dX = (_autoMaxX - _autoMinX) / 2.0f;
        float dY = (_autoMaxY - _autoMinY) / 2.0f;
        float dZ = (_autoMaxZ - _autoMinZ) / 2.0f;
        if (dX < 10.0f) dX = 10.0f; // Bảo vệ chia cho 0
        if (dY < 10.0f) dY = 10.0f;
        if (dZ < 10.0f) dZ = 10.0f;
        float avgD = (dX + dY + dZ) / 3.0f;
        effScaleX  = avgD / dX; // Scale fallback trục X
        effScaleY  = avgD / dY; // Scale fallback trục Y
        effScaleZ  = avgD / dZ; // Scale fallback trục Z
    }

    // 1. Áp dụng Hard-iron (trừ offset tâm hình cầu) và Soft-iron (scale trục):
    //    Công thức: calibrated = (raw - offset) × scale
    float x = ((float)raw.x - effOffsetX) * effScaleX;
    float y = ((float)raw.y - effOffsetY) * effScaleY;
    float z = ((float)raw.z - effOffsetZ) * effScaleZ;

    // 2. Hoán đổi trục X và Y nếu nấm GPS bị lắp xoay góc 90 độ trên thân máy bay
    if (_swapXY) {
        float temp = x;
        x = y;
        y = temp;
    }

    // 3. Áp dụng dấu đảo chiều cho từng trục sau khi hoán đổi
    cal.x = x * _axisSignX;
    cal.y = y * _axisSignY;
    cal.z = z * _axisSignZ;
    cal.valid = true;
    
    return cal;
}

void QMC5883P::setAxisMapping(bool swapXY, float signX, float signY, float signZ) {
    _swapXY = swapXY; _axisSignX = signX; _axisSignY = signY; _axisSignZ = signZ;
}

void QMC5883P::getAxisMapping(bool &swapXY, float &signX, float &signY, float &signZ) {
    swapXY = _swapXY; signX = _axisSignX; signY = _axisSignY; signZ = _axisSignZ;
}

// Tính góc hướng mũi phẳng (Heading) đơn giản khi drone nằm phẳng tuyệt đối trên mặt đất.
// Trả về góc Heading trong dải [0, 360] độ (0 = Bắc, 90 = Đông, 180 = Nam, 270 = Tây) theo chuẩn hàng không NED.
float QMC5883P::getHeading() {
    QMC5883P_Data cal = readCalibrated();
    
    // Chuẩn hàng không NED (Bắc = 0, Đông = +90): atan2(-Y, X)
    float heading = atan2f(-cal.y, cal.x) * (180.0f / M_PI);
    
    // Chuẩn hóa góc về khoảng dương [0, 360] độ
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    return heading;
}

// Tính toán góc hướng mũi tuyệt đối có bù nghiêng 3D (Tilt-Compensated Heading).
// Chiếu các vector từ trường chéo 3D (X, Y, Z) về mặt phẳng ngang mặt đất bằng ma trận xoay Euler (Roll/Pitch).
// 
// Công thức chiếu ma trận xoay lượng giác:
// X_horiz = X * cos(Pitch) + Y * sin(Pitch) * sin(Roll) + Z * sin(Pitch) * cos(Roll)
// Y_horiz = Y * cos(Roll)  - Z * sin(Roll)
float QMC5883P::getHeadingTiltCompensated(float rollDeg, float pitchDeg) {
    QMC5883P_Data cal = readCalibrated();
    
    // 1. Quy đổi góc nghiêng Roll/Pitch từ Độ sang Radian
    float rollRad  = rollDeg  * (M_PI / 180.0f);
    float pitchRad = pitchDeg * (M_PI / 180.0f);
    
    float cosRoll  = cosf(rollRad);
    float sinRoll  = sinf(rollRad);
    float cosPitch = cosf(pitchRad);
    float sinPitch = sinf(pitchRad);
    
    // 2. Chiếu lượng giác đưa vector từ trường 3D về mặt phẳng ngang song song với mặt đất
    float xHoriz = cal.x * cosPitch + cal.y * sinPitch * sinRoll + cal.z * sinPitch * cosRoll;
    float yHoriz = cal.y * cosRoll  - cal.z * sinRoll;
    
    // 3. Tính góc Heading theo chiều quay chuẩn hàng không NED (Bắc = 0, Đông = 90, Nam = 180, Tây = 270)
    float heading = atan2f(-yHoriz, xHoriz) * (180.0f / M_PI);
    
    // 4. Chuẩn hóa góc về khoảng dương [0, 360] độ
    if (heading < 0.0f) {
        heading += 360.0f;
    }
    return heading;
}

// =========================================================================
// CÁC HÀM GIAO TIẾP BUS I2C TẦNG THẤP
// =========================================================================

void QMC5883P::writeRegister(uint8_t reg, uint8_t data) {
    Wire.beginTransmission(_address);
    Wire.write(reg);
    Wire.write(data);
    Wire.endTransmission();
}

uint8_t QMC5883P::readRegister(uint8_t reg) {
    uint8_t data = 0;
    Wire.beginTransmission(_address);
    Wire.write(reg);
    Wire.endTransmission(false);
    
    Wire.requestFrom(_address, (uint8_t)1);
    if (Wire.available()) {
        data = Wire.read();
    }
    return data;
}

void QMC5883P::readRegisters(uint8_t reg, uint8_t count, uint8_t* dest) {
    Wire.beginTransmission(_address);
    Wire.write(reg);
    Wire.endTransmission(false); // Repeated Start để duy trì kiểm soát bus I2C
    
    Wire.requestFrom(_address, count);
    for (uint8_t i = 0; i < count; i++) {
        if (Wire.available()) {
            dest[i] = Wire.read();
        } else {
            dest[i] = 0; // Đề phòng lỗi I2C trả về 0 tránh treo luồng
        }
    }
}