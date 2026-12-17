#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <WiFi.h>

// --- FILE CẤU HÌNH TẬP TRUNG TRONG src/config/ ---
#include "src/config/Config.h"
#include "src/config/DebugUtils.h"

// --- TRỎ VÀO TỪNG MODULE TRONG src ---
#include "src/control/Controller.h"
#include "src/drivers/EspNowManager.h"
#include "src/drivers/RC_Receiver.h"
#include "src/estimation/AttitudeEstimator.h"
#include "src/estimation/ESEKF_Attitude.h"
#include "src/estimation/Kalman2D_Altitude.h"
#include "src/sensors/Baro_BMP388.h"
#include "src/sensors/ICM20602.h"
#include "src/sensors/QMC5883P.h"
#include "src/sensors/Range_MT06.h"
#include "src/system/Calibration.h"
#include "src/system/FlightTasks.h"
#include "src/system/ParamManager.h"
#include "src/system/SensorManager.h"

extern volatile bool pendingGcsCalibAccel;
extern volatile bool pendingGcsCalibRc;
extern volatile bool pendingGcsCalibCompass;
extern volatile bool isSystemArmed;
extern bool request_recalib;
extern float currentYaw;

// --- BIẾN TOÀN CỤC ---
ICM20602 imu(ICM_CS_PIN);
Baro_BMP388 baro;
Preferences prefs;

// [ESEKF] Bộ ước lượng tư thế 6 trạng thái Error-State EKF (Quaternion + Gyro Bias)

ESEKF_Attitude ekf;
// [ĐÃ XÓA kalmanZ toàn cục trùng lặp - Đã dùng altHold.kalmanZ bên trong AltHold]
Kalman2D_Position kalman2D_PosX(Q_ACCEL_XY_NOISE, R_GPS_POS_NOISE,
                                R_GPS_VEL_NOISE);
Kalman2D_Position kalman2D_PosY(Q_ACCEL_XY_NOISE, R_GPS_POS_NOISE,
                                R_GPS_VEL_NOISE);
QMC5883P compass;
FlightController fc;
TaskHandle_t taskImuHandle = NULL, taskI2cHandle = NULL, taskRcHandle = NULL,
             taskFcHandle = NULL, taskTeleHandle = NULL, taskMt06Handle = NULL;

// Hàm hỗ trợ khóa ESC an toàn (Safety Lock)
void lockESC() {

  ledcAttach(MOTOR1_PIN, 400, 14);
  ledcAttach(MOTOR2_PIN, 400, 14);
  ledcAttach(MOTOR3_PIN, 400, 14);
  ledcAttach(MOTOR4_PIN, 400, 14);

  // Tính toán Duty Cycle cho xung 1000us (Mốc ga đáy chuẩn sau khi Calib)
  uint32_t minDuty = (uint32_t)(1000 * 6.5536f);

  // Xuất xung 1000us liên tục để ESC nhận diện mức ga đáy và mở khóa
  ledcWrite(MOTOR1_PIN, minDuty);
  ledcWrite(MOTOR2_PIN, minDuty);
  ledcWrite(MOTOR3_PIN, minDuty);
  ledcWrite(MOTOR4_PIN, minDuty);
}

void setup() {
  // ----------------------------------------------------------
  // BƯỚC 1: SAFETY FIRST - KHÓA ESC NGAY LẬP TỨC (Xuất ga Min)
  // ----------------------------------------------------------
  lockESC();

  // ----------------------------------------------------------
  // BƯỚC 2: SERIAL & GIAO TIẾP VẬT LÝ & KHỞI ĐỘNG HỆ THỐNG
  // ----------------------------------------------------------
  Serial.begin(115200);
  // Lưu ý: Không gọi Serial2.begin() sớm tại đây để GPS_UBLOX::begin() toàn quyền
  // cấp phát bộ đệm RX 2048 bytes và tự cấu hình UBX-NAV-PVT 10Hz cho u-blox M10.
  delay(1000);

  // KHỞI TẠO MẠNG TRUYỀN THÔNG KHÔNG DÂY ĐỂ CÓ THỂ GỬI LOG
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  uint8_t gcsMac[] = GCS_MAC_ADDRESS;
  espNetwork.begin(ROLE_DRONE, gcsMac);

  // BẮT TAY SỚM VỚI GCS (chờ tối đa 1.5 giây để thông tuyến truyền thông)
  DEBUG_PRINTLN("[INFO] Dang tim kiem Tram GCS...");
  uint32_t gcsWaitStart = millis();
  while (millis() - gcsWaitStart < 1500) {
    if (espNetwork.isLinked()) break;
    TelemetryPacket pingPkg = {};
    pingPkg.msgType = PING;
    pingPkg.timestamp = millis();
    espNetwork.sendTelemetry(pingPkg);
    delay(200);
  }
  if (espNetwork.isLinked()) {
    DEBUG_PRINTLN("[START] Da bat tay voi GCS thanh cong!");
  } else {
    DEBUG_PRINTLN("[WARN] GCS chua ket noi, chuyen sang che do bay doc lap (Offline).");
  }

  espNetwork.sendGCSMessage(0, "=== KHOI DONG DRONE (ESP32-S3) ===");
  espNetwork.sendGCSMessage(0, "Khoi tao ESC... OK");

  // ----------------------------------------------------------
  // BƯỚC 3: SENSOR INIT - KIỂM TRA PHẦN CỨNG
  // ----------------------------------------------------------
  DEBUG_PRINTLN("[INFO] Kiem tra phan cung cam bien...");

  SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
  delay(100);

  if (!imu.begin()) {
    DEBUG_PRINTLN("[ERROR] Khong tim thay ICM20602!");
    espNetwork.sendGCSMessage(2, "Loi: Khong tim thay ICM20602!");
    while (1) {
      delay(100);
    }
  }
  DEBUG_PRINTLN("[OK] Da khoi tao ICM20602 thanh cong.");
  espNetwork.sendGCSMessage(0, "IMU ICM20602: OK");

  if (!baro.init(I2C_SDA_PIN, I2C_SCL_PIN, BMP388_I2C_ADDRESS)) {
    DEBUG_PRINTLN("[ERROR] Khong tim thay BMP388! He thong dung hoat dong.");
    espNetwork.sendGCSMessage(2, "Loi: Khong tim thay BMP388!");
    while (1) {
      delay(100);
    }
  }
  Wire.setTimeOut(50); // Thiết lập thời gian chờ tối đa 50ms chống treo bus I2C
  DEBUG_PRINTLN("[OK] Da khoi tao BMP388 thanh cong.");
  espNetwork.sendGCSMessage(0, "Baro BMP388: OK");

  // Khởi tạo La bàn QMC5883P
  if (!compass.begin(I2C_SDA_PIN, I2C_SCL_PIN)) {
    DEBUG_PRINTLN("[ERROR] Khong tim thay La ban QMC5883P!");
    espNetwork.sendGCSMessage(2, "Loi: Khong tim thay QMC5883P!");
  } else {
    DEBUG_PRINTLN("[OK] Da khoi tao QMC5883P thanh cong.");
    espNetwork.sendGCSMessage(0, "Mag QMC5883P: OK");

    // Đọc thông số calib đã được lưu vào Flash NVS bằng hàm chuẩn dùng chung
    Calibration::loadCompassCalib(compass, prefs);
    compass.setAxisMapping(MAG_AXIS_SWAP_XY, MAG_AXIS_SIGN_X, MAG_AXIS_SIGN_Y, MAG_AXIS_SIGN_Z);
  }

  // Khởi tạo cảm biến khoảng cách ToF Laser MT-06 (MicoLink UART @ 115200bps)
  rangeMT06.init(MT06_PIN_1, MT06_PIN_2, MT06_BAUDRATE);
  DEBUG_PRINTF("[OK] Da khoi tao MT-06 Range Sensor tren GPIO %d\n", rangeMT06.getActivePin());
  espNetwork.sendGCSMessage(0, "Range MT06: OK");

  // ----------------------------------------------------------
  // BƯỚC 4: KHOI TAO RC RECEIVER
  // ----------------------------------------------------------
  DEBUG_PRINTLN("[INFO] Chuan bi chay rc.init()...");
  rc.init();
  DEBUG_PRINTLN("[OK] kHỞI TẠO rc.init() thanh cong!");
  espNetwork.sendGCSMessage(0, "RC Receiver: OK");

  // ----------------------------------------------------------
  // BƯỚC 5: CALIBRATION CHECK
  // ----------------------------------------------------------
  DEBUG_PRINTLN("\n==================================================");
  DEBUG_PRINTLN("=> CO 5 GIAY DE LUA CHON HIEU CHUAN:");
  DEBUG_PRINTLN("   - Nhan 'c' hoac 'C' de Calib Accel (Gia toc ke)");
  DEBUG_PRINTLN("   - Nhan 'r' hoac 'R' de Calib Tay Cam (CRSF RC)");
  DEBUG_PRINTLN(
      "=> LUU Y: Khi calib Accel, phai dat Drone nam yen tren mat phang!");
  DEBUG_PRINTLN("==================================================\n");

  uint32_t waitCalibStart = millis();
  char userChoice = 0; // Lựa chọn hiệu chuẩn

  while (millis() - waitCalibStart < 5000) {
    if (Serial.available() > 0) {
      char cmd = Serial.read();
      if (cmd == 'c' || cmd == 'C' || cmd == 'r' || cmd == 'R') {
        userChoice = cmd;
        while (Serial.available())
          Serial.read();
        break;
      }
    }
    static uint32_t lastDot = 0;
    if (millis() - lastDot > 1000) {
      DEBUG_PRINT(".");
      lastDot = millis();
    }
    delay(10);
  }
  DEBUG_PRINTLN("");

  if (userChoice == 'c' || userChoice == 'C') {
    DEBUG_PRINTLN("\n[CMD] BAT DAU HIEU CHUAN GIA TOC THEO LENH...");
    delay(2000);
    Calibration::runAccelCalib(imu, prefs);
    DEBUG_PRINTLN("[CMD] HIEU CHUAN HOAN TAT!");
  } else if (userChoice == 'r' || userChoice == 'R') {
    DEBUG_PRINTLN("\n[CMD] BAT DAU HIEU CHUAN TAY CAM CRSF...");
    rc.runCalibration();
    DEBUG_PRINTLN("[CMD] HIEU CHUAN TAY CAM HOAN TAT!");
  } else {
    DEBUG_PRINTLN(
        "[INFO] Het thoi gian cho. Bo qua hieu chuan, lay du lieu cu.");
  }
       
  Calibration::begin(imu, prefs);
  sensorManager.init();

  // 1. Nạp các tham số hệ thống runtime (bộ lọc, limits, geofence, ...) từ Flash NVS
  loadParams();
  // 2. Nạp lại giá trị PID & mức ga lơ lửng đã học từ Flash NVS
  loadPID();
  // 3. Tự động khôi phục kịch bản Auto Mission từ Single-Blob Flash NVS
  if (missionManager.loadFromNVS() && missionManager.getActiveCount() > 0) {
    espNetwork.sendGCSMessage(0, "NVS: Da khoi phuc %u Waypoints!", missionManager.getActiveCount());
  }

  // ----------------------------------------------------------
  // BƯỚC 6: CHUYỂN GIAO SANG RUNTIME & CÁC TASK FREERTOS
  // ----------------------------------------------------------
  DEBUG_PRINTLN("[OK] He thong san sang bay! Kich hoat FreeRTOS...");
  espNetwork.sendGCSMessage(0, "He thong san sang bay!");
  espNetwork.setBootMode(false); // Bàn giao việc phát sóng cho Task_Telemetry

  // Core 0: Cảm biến ngoại vi chậm & Truyền thông không dây Wi-Fi / ESP-NOW / CRSF
  xTaskCreatePinnedToCore(Task_ReadI2C_Sensors, "I2C_Sensors", 4096, NULL, 4, &taskI2cHandle, 0); // Đọc Baro + Compass trên 1 Task (Core 0)
  xTaskCreatePinnedToCore(Task_ReadRC, "RC", 4096, NULL, 4, &taskRcHandle, 0);
  xTaskCreatePinnedToCore(Task_ReadGPS, "GPS", 4096, NULL, 4, NULL, 0); // Đọc GPS ở Core 0, độ ưu tiên 4
  xTaskCreatePinnedToCore(Task_ReadMT06, "MT06", 4096, NULL, 4, &taskMt06Handle, 0); // Đọc Lidar MT-06 ở Core 0, độ ưu tiên 4
  xTaskCreatePinnedToCore(Task_Telemetry, "Tele", 4096, NULL, 1, &taskTeleHandle, 0);

  // Core 1: Dành riêng cho Lấy mẫu IMU 1000Hz (Pri 6) & Điều khiển bay thời gian thực 500Hz (Pri 5)
  // Khởi tạo Task_FlightControl trước để taskFcHandle sẵn sàng nhận xung đánh thức từ Task_ReadIMU
  xTaskCreatePinnedToCore(Task_FlightControl, "FC", 8192, NULL, 5, &taskFcHandle, 1);
  xTaskCreatePinnedToCore(Task_ReadIMU, "IMU", 4096, NULL, 6, &taskImuHandle, 1);
}

void loop() {
  // Xử lý các lệnh USB Serial tại thời điểm chạy
  handleSerialCommands();

  vTaskDelay(pdMS_TO_TICKS(100));
}