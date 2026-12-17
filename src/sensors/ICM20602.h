#ifndef ICM20602_H
#define ICM20602_H

#include <Arduino.h>
#include <SPI.h>

// Lớp điều khiển cảm biến quán tính IMU 6 trục ICM-20602 (InvenSense / TDK).
// ĐẶC ĐIỂM KỸ THUẬT:
// - Giao tiếp qua bus SPI tốc độ cao (up to 10MHz), cho phép đọc dữ liệu 1000Hz (1ms) cực nhanh.
// - Tích hợp Gia tốc kế 3 trục (Accelerometer) và Con quay hồi chuyển 3 trục (Gyroscope).
// - Cung cấp độ nhiễu thấp (Noise Density siêu thấp) hơn 3 lần so với thế hệ MPU-6050 cũ.
// - Tích hợp bộ lọc kỹ thuật số phần cứng DLPF (Digital Low Pass Filter) chống rung lắc cánh quạt.

// ==========================================
// TOÀN BỘ BẢN ĐỒ THANH GHI (REGISTER MAP)
// ==========================================
#define REG_XG_OFFS_TC_H     0x04 // Thanh ghi Bias nhiệt độ Gyro X (Cao)
#define REG_XG_OFFS_TC_L     0x05 // Thanh ghi Bias nhiệt độ Gyro X (Thấp)
#define REG_YG_OFFS_TC_H     0x07 // Thanh ghi Bias nhiệt độ Gyro Y (Cao)
#define REG_YG_OFFS_TC_L     0x08 // Thanh ghi Bias nhiệt độ Gyro Y (Thấp)
#define REG_ZG_OFFS_TC_H     0x0A // Thanh ghi Bias nhiệt độ Gyro Z (Cao)
#define REG_ZG_OFFS_TC_L     0x0B // Thanh ghi Bias nhiệt độ Gyro Z (Thấp)
#define REG_SELF_TEST_X_ACCEL 0x0D // Thanh ghi Tự kiểm tra phần cứng Accel X
#define REG_SELF_TEST_Y_ACCEL 0x0E // Thanh ghi Tự kiểm tra phần cứng Accel Y
#define REG_SELF_TEST_Z_ACCEL 0x0F // Thanh ghi Tự kiểm tra phần cứng Accel Z
#define REG_XG_OFFS_USRH     0x13 // Thanh ghi Offset người dùng Gyro X (Cao)
#define REG_XG_OFFS_USRL     0x14 // Thanh ghi Offset người dùng Gyro X (Thấp)
#define REG_YG_OFFS_USRH     0x15 // Thanh ghi Offset người dùng Gyro Y (Cao)
#define REG_YG_OFFS_USRL     0x16 // Thanh ghi Offset người dùng Gyro Y (Thấp)
#define REG_ZG_OFFS_USRH     0x17 // Thanh ghi Offset người dùng Gyro Z (Cao)
#define REG_ZG_OFFS_USRL     0x18 // Thanh ghi Offset người dùng Gyro Z (Thấp)
#define REG_SMPLRT_DIV       0x19 // Thanh ghi Tỷ lệ chia tần số lấy mẫu (Sample Rate Divider)
#define REG_CONFIG           0x1A // Thanh ghi Cấu hình DLPF cho Gyro và FSYNC
#define REG_GYRO_CONFIG      0x1B // Thanh ghi Cấu hình dải đo Gyro (FS_SEL)
#define REG_ACCEL_CONFIG     0x1C // Thanh ghi Cấu hình dải đo Accel (AFS_SEL)
#define REG_ACCEL_CONFIG_2   0x1D // Thanh ghi Cấu hình DLPF và tần số lấy mẫu cho Accel
#define REG_LP_MODE_CFG      0x1E // Thanh ghi Cấu hình chế độ tiết kiệm năng lượng
#define REG_ACCEL_WOM_X_THR  0x20 // Ngưỡng báo động thức dậy theo chuyển động X
#define REG_ACCEL_WOM_Y_THR  0x21 // Ngưỡng báo động thức dậy theo chuyển động Y
#define REG_ACCEL_WOM_Z_THR  0x22 // Ngưỡng báo động thức dậy theo chuyển động Z
#define REG_FIFO_EN          0x23 // Thanh ghi Kích hoạt bộ đệm FIFO
#define REG_FSYNC_INT        0x36 // Trạng thái ngắt FSYNC
#define REG_INT_PIN_CFG      0x37 // Cấu hình chân ngắt INT (Active High/Low, Push-Pull/Open-Drain)
#define REG_INT_ENABLE       0x38 // Kích hoạt các nguồn ngắt (Data Ready INT)
#define REG_FIFO_WM_INT_STAT 0x39 // Trạng thái ngắt ngưỡng FIFO
#define REG_INT_STATUS       0x3A // Thanh ghi Trạng thái ngắt (Data Ready Flag)

// Thanh ghi dữ liệu cảm biến thô (Đọc liên tục 14 Bytes Burst Read từ 0x3B đến 0x48)
#define REG_ACCEL_XOUT_H     0x3B // Gia tốc X (Byte Cao)
#define REG_ACCEL_XOUT_L     0x3C // Gia tốc X (Byte Thấp)
#define REG_ACCEL_YOUT_H     0x3D // Gia tốc Y (Byte Cao)
#define REG_ACCEL_YOUT_L     0x3E // Gia tốc Y (Byte Thấp)
#define REG_ACCEL_ZOUT_H     0x3F // Gia tốc Z (Byte Cao)
#define REG_ACCEL_ZOUT_L     0x40 // Gia tốc Z (Byte Thấp)
#define REG_TEMP_OUT_H       0x41 // Nhiệt độ (Byte Cao)
#define REG_TEMP_OUT_L       0x42 // Nhiệt độ (Byte Thấp)
#define REG_GYRO_XOUT_H      0x43 // Vận tốc góc Roll Gyro X (Byte Cao)
#define REG_GYRO_XOUT_L      0x44 // Vận tốc góc Roll Gyro X (Byte Thấp)
#define REG_GYRO_YOUT_H      0x45 // Vận tốc góc Pitch Gyro Y (Byte Cao)
#define REG_GYRO_YOUT_L      0x46 // Vận tốc góc Pitch Gyro Y (Byte Thấp)
#define REG_GYRO_ZOUT_H      0x47 // Vận tốc góc Yaw Gyro Z (Byte Cao)
#define REG_GYRO_ZOUT_L      0x48 // Vận tốc góc Yaw Gyro Z (Byte Thấp)

#define REG_SIGNAL_PATH_RST  0x68 // Reset đường truyền tín hiệu cảm biến
#define REG_ACCEL_INTEL_CTRL 0x69 // Điều khiển tính năng thông minh của Accel
#define REG_USER_CTRL        0x6A // Điều khiển chế độ FIFO và Master I2C
#define REG_PWR_MGMT_1       0x6B // Quản lý nguồn 1 (Clock Source, Reset, Sleep)
#define REG_PWR_MGMT_2       0x6C // Quản lý nguồn 2 (Bật/Tắt riêng từng trục Accel/Gyro)
#define REG_I2C_IF           0x70 // Thanh ghi Vô hiệu hóa I2C để cố định chế độ SPI
#define REG_FIFO_COUNTH      0x72 // Số lượng byte hiện có trong FIFO (Cao)
#define REG_FIFO_COUNTL      0x73 // Số lượng byte hiện có trong FIFO (Thấp)
#define REG_FIFO_R_W         0x74 // Cổng Đọc/Ghi dữ liệu FIFO
#define REG_WHO_AM_I         0x75 // Thanh ghi nhận dạng thiết bị (Giá trị mặc định của ICM-20602 là 0x12)

// ==========================================
// CÁC ENUM CẤU HÌNH DẢI ĐO BỘ CẢM BIẾN
// ==========================================

// Dải đo vận tốc góc tối đa của Gyroscope (Full Scale Range)
enum GyroScale {
    GYRO_SCALE_250DPS  = 0x00, // ±250 độ/giây (Độ phân giải cao nhất: 131 LSB/dps)
    GYRO_SCALE_500DPS  = 0x08, // ±500 độ/giây (Độ phân giải: 65.5 LSB/dps)
    GYRO_SCALE_1000DPS = 0x10, // ±1000 độ/giây (Độ phân giải: 32.8 LSB/dps)
    GYRO_SCALE_2000DPS = 0x18  // ±2000 độ/giây (Mặc định cho Drone nhào lộn: 16.4 LSB/dps)
};

// Dải đo gia tốc trọng trường tối đa của Accelerometer (Full Scale Range)
enum AccelScale {
    ACCEL_SCALE_2G  = 0x00, // ±2g (Độ phân giải cao nhất: 16384 LSB/g)
    ACCEL_SCALE_4G  = 0x08, // ±4g (Độ phân giải: 8192 LSB/g)
    ACCEL_SCALE_8G  = 0x10, // ±8g (Mặc định tối ưu cho Drone: 4096 LSB/g)
    ACCEL_SCALE_16G = 0x18  // ±16g (Độ phân giải: 2048 LSB/g)
};

// ==========================================
// CẤU TRÚC LƯU TRỮ DỮ LIỆU CHUẨN SI
// ==========================================

// Cấu trúc dữ liệu thô đã quy đổi sang đơn vị chuẩn (g cho Accel, deg/s cho Gyro, degC cho Temp)
struct ICM20602_Data {
    float accelX, accelY, accelZ; // Gia tốc trọng trường 3 trục (đơn vị: g)
    float gyroX, gyroY, gyroZ;    // Vận tốc góc 3 trục (đơn vị: deg/s)
    float temperature;           // Nhiệt độ chip (đơn vị: độ C)
};

// Cấu trúc lưu trữ góc nghiêng thô tích lũy
struct ICM20602_Angles {
    float accelRoll, accelPitch;          // Góc nghiêng tĩnh tính từ gia tốc kế (độ)
    float gyroRoll, gyroPitch, gyroYaw;   // Góc nghiêng động tích lũy từ Gyro (độ)
};

// ==========================================
// LỚP THƯ VIỆN CHÍNH (CLASS ICM20602)
// ==========================================
class ICM20602 {
public:
    // Khởi tạo đối tượng cảm biến ICM-20602 với chân Chọn Chip SPI (CS)
    ICM20602(uint8_t csPin);
    
    // Khởi động bus SPI, cấu hình dải đo ±2000dps / ±8g, bật bộ lọc phần cứng DLPF 176Hz
    // Trả về true nếu đọc đúng chip ID 0x12 từ thanh ghi WHO_AM_I, false nếu lỗi kết nối phần cứng
    bool begin();

    // Cài đặt dải đo tối đa cho Gyroscope
    void setGyroScale(GyroScale scale);

    // Cài đặt dải đo tối đa cho Accelerometer
    void setAccelScale(AccelScale scale);
    
    // Đọc liên tục 14 Bytes qua bus SPI (Burst Read) chứa toàn bộ Gia tốc, Nhiệt độ và Gyro 3 trục
    // Trả về cấu trúc ICM20602_Data đã trừ Bias và nhân tỷ lệ quy đổi sang chuẩn SI
    ICM20602_Data readAll();

    // Tính toán góc thô từ dữ liệu cảm biến
    ICM20602_Angles RawAngles(ICM20602_Data data);

    // HÀM HIỆU CHUẨN SAI SỐ TĨNH (CALIBRATION)
    // Hiệu chuẩn tĩnh Gyroscope khi drone đứng yên (Stillness Check 3000 mẫu)
    void calibrateGyro(int samples = 3000);

    // Hiệu chuẩn cân bằng phẳng Accelerometer Level Calibration
    void calibrateAccel(int samples = 5000);

    // Giao tiếp lưu trữ giá trị hiệu chuẩn Bias với Flash NVS
    void setAccelBias(float x, float y, float z);
    void getAccelBias(float &x, float &y, float &z);

    void setGyroBias(float x, float y, float z);
    void getGyroBias(float &x, float &y, float &z);

private:
    uint8_t _csPin;    // Chân Chip Select SPI
    
    float _accelRes;   // Tỷ lệ quy đổi LSB sang g của gia tốc kế
    float _gyroRes;    // Tỷ lệ quy đổi LSB sang deg/s của con quay hồi chuyển

    uint32_t _lastTime;      // Mốc thời gian vi mô (micros) của lần đọc trước để tính dt
    ICM20602_Angles _angles; // Cấu trúc lưu tích lũy góc Gyro

    // BIẾN LƯU TRỮ SAI SỐ TĨNH BIAS KHẢ HIỆU
    float _gyroBiasX, _gyroBiasY, _gyroBiasZ;
    float _accelBiasX, _accelBiasY, _accelBiasZ;
    
    // Đọc/Ghi thanh ghi tầng thấp qua SPI
    void writeRegister(uint8_t reg, uint8_t data);
    uint8_t readRegister(uint8_t reg);
    void readRegisters(uint8_t reg, uint8_t count, uint8_t* dest);
    void updateResolutions(GyroScale gScale, AccelScale aScale);
};

#endif // ICM20602_H