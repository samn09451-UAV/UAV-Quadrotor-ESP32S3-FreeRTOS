#ifndef CONFIG_H
#define CONFIG_H

// ==========================================
// 1. CẤU HÌNH GIAO TIẾP ESP-NOW (HARDCODE MAC)
// ==========================================
#define GCS_MAC_ADDRESS {0x3C, 0x0F, 0x02, 0xA4, 0xED, 0x84} // Địa chỉ MAC của trạm mặt đất GCS (ESP32-C3)

// Hằng số chuyển đổi góc (dùng chung cho toàn dự án)
#ifndef DEG_TO_RAD
#define DEG_TO_RAD (PI / 180.0f)
#endif

// ==========================================
// 2. CẤU HÌNH CHÂN CẢM BIẾN (SPI - ICM20602 & I2C - BMP388 / QMC5883P)
// ==========================================
#define ICM_CS_PIN    15 // Chân chọn chip SPI (Chip Select)
#define SPI_MOSI_PIN  17 // Chân SPI Master Out Slave In
#define SPI_MISO_PIN  18 // Chân SPI Master In Slave Out
#define SPI_SCLK_PIN  16 // Chân xung nhịp SPI Clock

#define I2C_SDA_PIN   21 // Chân dữ liệu I2C SDA
#define I2C_SCL_PIN   36 // Chân xung nhịp I2C SCL
#define BMP388_I2C_ADDRESS 0x76 // Địa chỉ I2C của áp kế BMP388

// ĐỘ LỆCH TỪ THIÊN ĐỊA PHƯƠNG TẠI VIỆT NAM (MAGNETIC DECLINATION)
// Đơn vị: Độ (deg). Căn chỉnh góc La bàn về trùng khớp 100% với hướng Bắc Địa Lý (True North) của GPS
#define MAG_DECLINATION_DEG -1.7f // Đơn vị: Độ (deg)

// ==========================================
// 3. CẤU HÌNH CHÂN ĐỘNG CƠ (PWM SERVO / ESC)
// ==========================================
#define MOTOR1_PIN    6  // Động cơ 1 (Trước - Phải)
#define MOTOR2_PIN    4  // Động cơ 2 (Sau - Phải)
#define MOTOR3_PIN    5  // Động cơ 3 (Sau - Trái)
#define MOTOR4_PIN    7  // Động cơ 4 (Trước - Trái)

// ==========================================
// 4. CẤU HÌNH TAY CẦM RC (CRSF / ExpressLRS - UART_2)
// ==========================================
// #define RC_PIN 14    // ← SBUS cũ (đã chuyển sang CRSF, giữ lại để tham khảo)

#define RC_RX_PIN     48      // GPIO 48: Nhận lệnh lái từ chân TX của ELRS Receiver
#define RC_TX_PIN     47      // GPIO 47: Gửi CRSF Telemetry sang chân RX của ELRS Receiver
#define CRSF_BAUDRATE 420000  // Baudrate chuẩn của giao thức CRSF/ExpressLRS

// ==========================================
// 5. CẤU HÌNH BỘ LỌC KALMAN 1D VÀ KALMAN 2D
// ==========================================
#define KALMAN_GYRO 0.5f  // Đơn vị: deg/s (Q - Gyro Noise con quay Gyroscope)
#define KALMAN_ACCEL 0.1f // Đơn vị: deg / g (R - Accel Noise gia tốc kế Accelerometer)

// CẤU HÌNH CẢM BIẾN TOF LASER RANGEFINDER (MICOAIR MT-06 qua UART DUAL-RX)
#define MT06_PIN_1          1       // Pad 1_TX trên PCB ESP32-S3 (GPIO 1)
#define MT06_PIN_2          2       // Pad 2_RX trên PCB ESP32-S3 (GPIO 2)
#define MT06_BAUDRATE       115200  // Tốc độ truyền chuẩn của MT-06 MicoLink

// THÔNG SỐ BỘ LỌC KALMAN 2D ĐỘ CAO Z & TOF LASER MT-06
#define Q_ACCEL_Z_NOISE        0.005f  // Đơn vị: m/s^2 (Phương sai nhiễu gia tốc đứng)
#define R_BARO_NOISE           0.050f  // Đơn vị: m^2 (Phương sai đo lường BMP388, tăng đầm quán tính IMU chống gió tạt ngang)
#define R_LIDAR_NOISE          0.005f  // Đơn vị: m^2 (Phương sai đo lường ToF MT-06 ở đúng nhịp thật 50Hz)
#define LIDAR_FADE_START       3.00f   // Dưới 3.00m: 100% Lidar MT-06
#define LIDAR_ALT_MAX          4.80f   // 3.00m -> 4.80m: chuyển giao mượt sang Áp kế BMP388 Normal Mode
#define LIDAR_ALT_MIN          0.02f   // Vùng mù tối thiểu 2cm của MT-06
#define MAX_LEAN_ANGLE_ALTHOLD 30.0f   // Giới hạn góc nghiêng tối đa an toàn trong chế độ AltHold (Độ)

// THÔNG SỐ BỘ LỌC KALMAN 2D VỊ TRÍ X/Y 
#define Q_ACCEL_XY_NOISE   0.50f // Đơn vị: m/s^2 (Phương sai nhiễu gia tốc ngang)
#define R_GPS_POS_NOISE    4.00f // Đơn vị: mét (m) (Phương sai nhiễu đo lường vị trí GPS)
#define R_GPS_VEL_NOISE    0.50f // Đơn vị: m/s (Phương sai nhiễu đo lường vận tốc Doppler GPS)
#define KALMAN_XY_GATE_M   5.0f  // Đơn vị: mét (m) (Ngưỡng lọc gai nhiễu vọt vị trí GPS)

// ==========================================
// 6. CẤU HÌNH PID (GÓC & TỐC ĐỘ GÓC)
// ==========================================

extern float KP_ANGLE_ROLL; 
extern float KP_ANGLE_PITCH; 
extern float KP_ANGLE_YAW;   

extern float KP_RATE_ROLL;   
extern float KI_RATE_ROLL;   
extern float KD_RATE_ROLL;   

extern float KP_RATE_PITCH;  
extern float KI_RATE_PITCH;  
extern float KD_RATE_PITCH;  

extern float KP_RATE_YAW;    
extern float KI_RATE_YAW;    
extern float KD_RATE_YAW;    

extern float PID_ALT_P;      
extern float PID_ALT_I;      
extern float PID_ALT_D;      
extern float PID_ALT_POS_P;  
#define PID_ALT_I_MAX      200.0f // Đơn vị: microgiây (us) (Giới hạn tích lũy khâu I độ cao)

extern float PID_POS_P;              
extern float MAX_ACCEL_XY;           // Đơn vị: m/s^2 (Gia tốc ngang tối đa)
extern float MAX_VEL_XY;             // Đơn vị: m/s (Vận tốc ngang tối đa)
extern float PID_VEL_XY_P;           // Hệ số P vận tốc PosHold
extern float PID_VEL_XY_I;           
extern float PID_VEL_XY_D;           
extern float PID_VEL_XY_I_MAX;       // Đơn vị: m/s 
extern float MAX_VEL_XY_STICK;       // Đơn vị: m/s 
extern float MAX_LEAN_ANGLE_POSHOLD;  // Đơn vị: Độ (deg) 

extern float GYRO_CUTOFF_FREQ;  // Đơn vị: Hz
extern float ACCEL_CUTOFF_FREQ; 
extern float DTERM_CUTOFF_FREQ; 

// ==========================================
// 7. CẤU HÌNH BAY CHẾ ĐỘ GIỮ ĐỘ CAO (FLIGHT DYNAMICS)
// ==========================================
#define MAX_VERTICAL_SPEED 2.0f   // Đơn vị: m/s (Vận tốc leo/hạ độ cao tối đa)
#define HOVER_THROTTLE     1450.0f // Đơn vị: microgiây (us) (Mức ga lơ lửng mặc định)

// ==========================================
// CẤU HÌNH XUNG ĐIỀU KHIỂN DỐC XUNG PWM (PWM DUTY)
// ==========================================
#define MIN_THROTTLE       1000   // Đơn vị: microgiây (us) (Xung ga đáy tối đa)
#define MAX_THROTTLE       2000   
#define MOTOR_IDLE_SPEED   1090.0f // Đơn vị: microgiây (us) mức khởi động mềm của chế độ auto dưới đất 
#define MOTOR_MIN_PWM      1100.0f 
#define MOTOR_MAX_PWM      1800.0f 

// ==========================================
// 8. CẤU HÌNH HIỆU CHUẨN TAY CẦM (RC CALIBRATION)
// Đơn vị: SBUS Raw Counts (Giá trị số thô 11-bit SBUS, 172 = 1000us, 1811 = 2000us)
// ==========================================
#define RC_ROLL_MIN        172  
#define RC_ROLL_MAX        1811 
#define RC_PITCH_MIN       172  
#define RC_PITCH_MAX       1811 
#define RC_THROTTLE_MIN    172  
#define RC_THROTTLE_MAX    1811 
#define RC_YAW_MIN         172  
#define RC_YAW_MAX         1811 

// ==========================================
// 9. CẤU HÌNH GPS UART (SERIAL2 TRÊN ESP32-S3)
// ==========================================
#define GPS_RX_PIN    12   
#define GPS_TX_PIN    13   
#define GPS_BAUDRATE  115200  // Module BZGNSS BZ-251 (u-blox M10) đã cấu hình 115200 baud qua u-center 2 và lưu vào BBR

// ==========================================
// 10. THÔNG SỐ BỘ LỌC KALMAN 2D YAW & LA BÀN
// ==========================================
#define KALMAN_YAW_GYRO_NOISE     0.5f  
#define KALMAN_YAW_BIAS_NOISE     0.003f 
#define KALMAN_YAW_COMPASS_NOISE   2.0f  

// Các tham số hiệu chuẩn la bàn mặc định dự phòng nếu Flash chưa có calib
#define MAG_OFFSET_X_DEFAULT      0.0f // Đơn vị: Gauss (Offset X dự phòng khi chưa calib Flash)
#define MAG_OFFSET_Y_DEFAULT      0.0f 
#define MAG_OFFSET_Z_DEFAULT      0.0f 
#define MAG_SCALE_X_DEFAULT       1.0f 
#define MAG_SCALE_Y_DEFAULT       1.0f 
#define MAG_SCALE_Z_DEFAULT       1.0f 

// Ánh xạ xoay trục la bàn BZ-251 (Trục X = Tiến, Trục Y = Phải khớp với khung thân máy bay NED)
#define MAG_AXIS_SWAP_XY          false
#define MAG_AXIS_SIGN_X           1.0f
#define MAG_AXIS_SIGN_Y          -1.0f
#define MAG_AXIS_SIGN_Z           1.0f

#endif // CONFIG_H
