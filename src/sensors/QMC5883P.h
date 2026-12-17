#ifndef QMC5883P_H
#define QMC5883P_H
 
#include <Arduino.h>
#include <Wire.h>

// Thư viện giao tiếp cảm biến từ trường / la bàn 3 trục QMC5883P (QMC Electronic).
// MỤC ĐÍCH:
// - Đo vector từ trường Trái Đất theo 3 trục (X, Y, Z) để xác định góc hướng mũi tuyệt đối (Heading/Yaw) của Drone.
// - Hỗ trợ bù nghiêng 3D (Tilt-Compensated Heading) dựa vào góc Roll/Pitch từ IMU, giữ chuẩn góc Yaw khi drone nghiêng phanh.
// - Hỗ trợ thuật toán hoán đổi trục (Axis Remapping) và hiệu chuẩn Hard-iron (Offsets) / Soft-iron (Scales).

// =================================================================
// BẢN ĐỒ THANH GHI CẢM BIẾN (REGISTER MAP)
// =================================================================
#define REG_MAG_XOUT_L       0x01 // Dữ liệu từ trường trục X (Byte thấp)
#define REG_MAG_XOUT_H       0x02 // Dữ liệu từ trường trục X (Byte cao)
#define REG_MAG_YOUT_L       0x03 // Dữ liệu từ trường trục Y (Byte thấp)
#define REG_MAG_YOUT_H       0x04 // Dữ liệu từ trường trục Y (Byte cao)
#define REG_MAG_ZOUT_L       0x05 // Dữ liệu từ trường trục Z (Byte thấp)
#define REG_MAG_ZOUT_H       0x06 // Dữ liệu từ trường trục Z (Byte cao)
#define REG_MAG_STATUS       0x09 // Thanh ghi trạng thái sẵn sàng dữ liệu (Data Ready Flag)
#define REG_MAG_CTRL1        0x0A // Thanh ghi điều khiển 1 (OSR, Range, ODR, Operating Mode)
#define REG_MAG_CTRL2        0x0B // Thanh ghi điều khiển 2
 
// =================================================================
// CÁC ENUM CẤU HÌNH HỆ THỐNG
// =================================================================

// Cấu hình Dải Đo Từ Trường (Full Scale Range) - Bit [5:4] của thanh ghi 0x0A
enum MagRange {
    MAG_RANGE_2G  = 0x00, // Dải đo ±2 Gauss (Độ nhạy cao nhất: 12000 LSB/Gauss)
    MAG_RANGE_8G  = 0x10, // Dải đo ±8 Gauss (Độ nhạy: 3000 LSB/Gauss)
    MAG_RANGE_12G = 0x20, // Dải đo ±12 Gauss (Mặc định tối ưu cho Drone: 2000 LSB/Gauss)
    MAG_RANGE_30G = 0x30  // Dải đo ±30 Gauss (Chống nhiễu động cơ điện lớn: 800 LSB/Gauss)
};
 
// Cấu hình Tần Số Lấy Mẫu (Output Data Rate) - Bit [3:2] của thanh ghi 0x0A
enum MagODR {
    MAG_ODR_10HZ  = 0x00, // Xuất dữ liệu 10 lần / giây (10Hz)
    MAG_ODR_50HZ  = 0x04, // Xuất dữ liệu 50 lần / giây (50Hz)
    MAG_ODR_100HZ = 0x08, // Xuất dữ liệu 100 lần / giây (100Hz)
    MAG_ODR_200HZ = 0x0C  // Xuất dữ liệu 200 lần / giây (200Hz, mặc định tối ưu cho Drone)
};
 
// Cấu hình Bộ Lọc Mẫu Trung Bình Nội Bộ (Oversampling Ratio) - Bit [7:6] của thanh ghi 0x0A
enum MagOSR {
    MAG_OSR_512 = 0x00, // Lấy trung bình 512 mẫu (Lọc nhiễu từ trường tốt nhất, mặc định)
    MAG_OSR_256 = 0x40, // Lấy trung bình 256 mẫu
    MAG_OSR_128 = 0x80, // Lấy trung bình 128 mẫu
    MAG_OSR_64  = 0xC0  // Lấy trung bình 64 mẫu (Nhanh nhất nhưng nhiễu)
};
 
// =================================================================
// CẤU TRÚC DỮ LIỆU ĐẦU RA
// =================================================================

// Cấu trúc dữ liệu thô đọc từ các thanh ghi ADC của QMC5883P
struct QMC5883P_RawData {
    int16_t x, y, z; // Dữ liệu số nguyên 16-bit có dấu thô đọc từ cảm biến
};
 
// Cấu trúc dữ liệu từ trường thực tế đã hiệu chuẩn và ánh xạ đúng trục tọa độ
struct QMC5883P_Data {
    float x, y, z; // Giá trị từ trường 3 trục đã bù Hard-iron/Soft-iron
    bool  valid;   // Cờ báo mẫu đọc I2C hợp lệ (chống tạo vector giả khi lỏng dây trả về 0,0,0)
};
 
// =================================================================
// LỚP THƯ VIỆN CHÍNH (CLASS QMC5883P)
// =================================================================
class QMC5883P {
public:
    // Hàm khởi tạo đối tượng la bàn QMC5883P
    QMC5883P();
    
    // Khởi tạo giao tiếp bus I2C, kiểm tra cảm biến và ghi thanh ghi cấu hình CTRL1/CTRL2
    bool begin(uint8_t sdaPin, uint8_t sclPin, uint8_t address = 0x2C);
    
    // Thay đổi dải đo, tần số lấy mẫu và tỷ lệ oversampling trực tiếp
    void setConfig(MagOSR osr, MagRange range, MagODR odr);
    
    // Đọc 6 bytes dữ liệu từ trường thô từ thanh ghi 0x01 đến 0x06
    QMC5883P_RawData readRaw();
    
    // Đọc dữ liệu từ trường đã qua hiệu chuẩn Offsets/Scales và chuyển đổi đúng hướng trục khung máy bay
    QMC5883P_Data readCalibrated();
    
    // Tính toán góc hướng mũi phẳng (Heading) không bù nghiêng [0, 360] độ
    float getHeading();
    
    // Tính toán góc hướng mũi tuyệt đối có bù nghiêng 3D (Tilt-Compensated Heading) với góc Roll/Pitch từ IMU (độ)
    // Trả về góc Yaw la bàn chuẩn [0, 360] độ không bị giật hay trượt khi drone nghiêng phanh PosHold.
    float getHeadingTiltCompensated(float rollDeg, float pitchDeg);

    // Nạp trực tiếp bộ số liệu hiệu chuẩn Hard-iron (Offset) và Soft-iron (Scale)
    void setCalibration(float offsetX, float offsetY, float offsetZ, float scaleX, float scaleY, float scaleZ);
    
    // Đọc bộ số liệu hiệu chuẩn hiện tại trong bộ nhớ RAM
    void getCalibration(float &offsetX, float &offsetY, float &offsetZ, float &scaleX, float &scaleY, float &scaleZ);

    // ===== TÍNH NĂNG ÁNH XẠ HƯỚNG TRỤC TỌA ĐỘ (AXIS REMAPPING) =====
    void setAxisMapping(bool swapXY, float signX, float signY, float signZ);
    void getAxisMapping(bool &swapXY, float &signX, float &signY, float &signZ);

private:
    uint8_t _address; // Địa chỉ I2C
    
    float _offsetX, _offsetY, _offsetZ; // Hard-iron Offsets
    float _scaleX, _scaleY, _scaleZ;    // Soft-iron Scales

    int16_t _autoMinX, _autoMaxX;       // Biến tự động dò min/max X (dự phòng khi chưa calib Flash)
    int16_t _autoMinY, _autoMaxY;       // Biến tự động dò min/max Y
    int16_t _autoMinZ, _autoMaxZ;       // Biến tự động dò min/max Z

    bool  _swapXY;                      // Cờ hoán đổi trục X/Y
    float _axisSignX, _axisSignY, _axisSignZ; // Dấu hướng trục (+1 hoặc -1)
    
    uint8_t _ctrl1RegVal; // Bộ đệm lưu trạng thái cấu hình thanh ghi CTRL1

    void writeRegister(uint8_t reg, uint8_t data);
    uint8_t readRegister(uint8_t reg);
    void readRegisters(uint8_t reg, uint8_t count, uint8_t* dest);
};

#endif // QMC5883P_H
