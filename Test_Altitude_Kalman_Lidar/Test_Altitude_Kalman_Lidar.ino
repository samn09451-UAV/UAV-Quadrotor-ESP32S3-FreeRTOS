/*
 * ==============================================================================
 * DỰ ÁN FLIGHT CONTROLLER ESP32-S3 - BỘ TEST CÔ LẬP DUNG HỢP ĐỘ CAO KALMAN 2D
 * ==============================================================================
 * Cảm biến tích hợp:
 *   1. Lidar ToF Rangefinder: MicoAir MT-06 (Laser ToF 6m, MicoLink Protocol @ 50Hz)
 *      - Cơ chế DUAL-RX Monitor: Đồng thời lắng nghe GPIO 1 (Pad 1_TX) & GPIO 2 (Pad 2_RX)
 *      - Triệt tiêu 100% nguồn ký sinh (Phantom Power) bằng Passive Listen (txPin = -1)
 *      - Bộ đệm phần cứng 2048 bytes chống tràn FIFO
 *   2. Áp kế khí quyển Barometer: BMP388 qua I2C @ 50Hz
 *   3. Con quay hồi chuyển & Gia tốc kế: ICM-20602 qua SPI @ 500Hz
 *
 * MỤC TIÊU KIỂM CHỨNG & TUNING:
 *   - Nắn thẳng tia laser hình học khi drone nghiêng: Z_lidar = d * cos(Roll) * cos(Pitch)
 *   - Khử 100% gia tốc ảo trục Z khi nghiêng bằng phép chiếu 3D chuẩn hàng không
 *   - Khử 100% trôi nhiệt của Barometer bằng mốc Lidar khi ở mặt đất và tầm thấp
 *   - Hòa trộn mềm Alpha Blending mượt mà giữa Lidar (tầm thấp) và Baro (tầm cao)
 *   - Quan sát các đường đồ thị thời gian thực qua Web Dashboard hoặc Serial Plotter
 *   - Tinh chỉnh tham số Q, R, Fade, Max linh hoạt trực tiếp từ Dashboard
 * ==============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>
#include <HardwareSerial.h>

// Nạp file cấu hình phần cứng trung tâm của dự án
#include "../src/config/Config.h"

// Định nghĩa biến tần số cắt bộ lọc LPF dùng trong AttitudeEstimator
float GYRO_CUTOFF_FREQ  = 80.0f;
float ACCEL_CUTOFF_FREQ = 55.0f;

// Nạp các driver phần cứng IMU & Barometer trực tiếp
#include "../src/sensors/ICM20602.h"
#include "../src/sensors/ICM20602.cpp"
#include "../src/sensors/Baro_BMP388.h"
#include "../src/sensors/Baro_BMP388.cpp"

// Nạp bộ ước lượng tư thế góc nghiêng (phục vụ bù nghiêng tia Lidar)
#include "../src/estimation/AttitudeEstimator.h"
#include "../src/estimation/AttitudeEstimator.cpp"
#include "../src/estimation/Kalman1D.h"
#include "../src/estimation/Kalman1D.cpp"
#include "../src/estimation/Kalman2D_Yaw.h"
#include "../src/estimation/Kalman2D_Yaw.cpp"

// Khởi tạo phần cứng IMU, Baro, Attitude
ICM20602 imu(ICM_CS_PIN);
Baro_BMP388 baro;
AttitudeEstimator attitude;
Preferences prefs;

// =============================================================================
// CẤU HÌNH PHẦN CỨNG UART KÉP CHO CẢM BIẾN MT-06 (DUAL-RX MONITOR)
// =============================================================================
#define PIN_MT06_1     1        // Pad 1_TX trên PCB ESP32-S3
#define PIN_MT06_2     2        // Pad 2_RX trên PCB ESP32-S3
#define MT06_BAUDRATE  115200   // Tốc độ truyền chuẩn của MT-06

// =============================================================================
// ĐỊNH NGHĨA GIAO THỨC MICOLINK (CHUẨN GỐC MICOAIR RANGE SENSOR MT-06)
// =============================================================================
#define MICOLINK_MSG_HEAD             0xEF
#define MICOLINK_MAX_PAYLOAD_LEN      64
#define MICOLINK_MSG_ID_RANGE_SENSOR  0x51

#pragma pack(push, 1)
typedef struct {
    uint32_t time_ms;       // Thời gian hoạt động (ms)
    uint32_t distance;      // Khoảng cách Lidar (mm)
    uint8_t  strength;      // Cường độ tín hiệu laser ToF (0 - 255)
    uint8_t  precision;     // Độ chính xác
    uint8_t  tof_status;    // Trạng thái (0: Invalid, 1: Valid, 2: Out of range)
    uint8_t  reserved1;     
    int16_t  flow_vel_x;    // Vận tốc Flow X (MT-06 không dùng)
    int16_t  flow_vel_y;    // Vận tốc Flow Y (MT-06 không dùng)
    uint8_t  flow_quality;  // Chất lượng Flow (MT-06 không dùng)
    uint8_t  flow_status;   // Trạng thái Flow (MT-06 không dùng)
    uint16_t reserved2;     
} MicolinkPayloadRange_t;
#pragma pack(pop)

typedef struct {
    uint8_t head;
    uint8_t dev_id;
    uint8_t sys_id;
    uint8_t msg_id;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[MICOLINK_MAX_PAYLOAD_LEN];
    uint8_t checksum;
    
    uint8_t status;
    uint8_t payload_cnt;
} MicolinkMsg_t;

// Biến trạng thái phân tích MT-06 trên 2 cổng UART
static MicolinkMsg_t mico_msg1, mico_msg2;

float    rawLidarM = 0.0f;
bool     isLidarRawValid = false;
uint32_t lastLidarPacketMs = 0;
uint32_t totalLidarPackets = 0;
uint32_t bytesOnPin1 = 0;
uint32_t bytesOnPin2 = 0;
uint32_t mt06PacketCounter = 0;
float    mt06PacketRateHz = 0.0f;
uint32_t lastMt06RateCheckMs = 0;
uint8_t  lastStrength = 0;
String   activePin = "CHUA RO";
String   activeProtocol = "DANG DO TIM...";

// =============================================================================
// THUẬT TOÁN GIẢI MÃ MICOLINK (CHECKSUM & STATE MACHINE)
// =============================================================================
bool micolink_check_sum(MicolinkMsg_t* msg) {
    uint8_t sum = msg->head + msg->dev_id + msg->sys_id + msg->msg_id + msg->seq + msg->len;
    for (uint8_t i = 0; i < msg->len; i++) {
        sum += msg->payload[i];
    }
    return (sum == msg->checksum);
}

bool micolink_parse_char(MicolinkMsg_t* msg, uint8_t data) {
    switch (msg->status) {
        case 0: // Tìm byte Header 0xEF
            if (data == MICOLINK_MSG_HEAD) {
                msg->head = data;
                msg->status = 1;
            }
            break;
        case 1:
            msg->dev_id = data;
            msg->status = 2;
            break;
        case 2:
            msg->sys_id = data;
            msg->status = 3;
            break;
        case 3:
            msg->msg_id = data;
            msg->status = 4;
            break;
        case 4:
            msg->seq = data;
            msg->status = 5;
            break;
        case 5:
            msg->len = data;
            if (msg->len == 0) {
                msg->status = 7;
            } else if (msg->len > MICOLINK_MAX_PAYLOAD_LEN) {
                msg->status = 0;
            } else {
                msg->payload_cnt = 0;
                msg->status = 6;
            }
            break;
        case 6:
            msg->payload[msg->payload_cnt++] = data;
            if (msg->payload_cnt >= msg->len) {
                msg->status = 7;
            }
            break;
        case 7:
            msg->checksum = data;
            msg->status = 0;
            if (micolink_check_sum(msg)) {
                return true;
            }
            break;
        default:
            msg->status = 0;
            msg->payload_cnt = 0;
            break;
    }
    return false;
}

// Hàm phân tích byte đến từ cảm biến MT-06 trên từng chân GPIO
void parseMT06Byte(uint8_t c, int fromPin) {
    if (fromPin == 1) bytesOnPin1++;
    else bytesOnPin2++;

    MicolinkMsg_t* pMico = (fromPin == 1) ? &mico_msg1 : &mico_msg2;

    if (micolink_parse_char(pMico, c)) {
        if (pMico->msg_id == MICOLINK_MSG_ID_RANGE_SENSOR) {
            MicolinkPayloadRange_t payload;
            memcpy(&payload, pMico->payload, sizeof(payload));

            // MT-06: Tầm đo 20mm (2cm) đến 6000mm (6.0m), trạng thái hợp lệ khi tof_status != 2
            if (payload.distance >= 20 && payload.distance <= 6000 && payload.tof_status != 2) {
                rawLidarM = (float)payload.distance / 1000.0f; // mm -> m
                isLidarRawValid = true;
            } else {
                isLidarRawValid = false;
            }

            lastStrength = payload.strength;
            lastLidarPacketMs = millis();
            totalLidarPackets++;
            mt06PacketCounter++;
            activePin = (fromPin == 1) ? "GPIO 1 (Pad 1_TX)" : "GPIO 2 (Pad 2_RX)";
            activeProtocol = "MICOLINK (0xEF)";
        }
    }
}

// =============================================================================
// CẤU TRÚC THAM SỐ TUNING KALMAN 2D ĐỘ CAO (CÓ THỂ CHỈNH REALTIME)
// =============================================================================
struct AltitudeKalmanParams {
    float Q_accel;          // Phương sai nhiễu mô hình gia tốc Z (m/s^2)
    float R_lidar;          // Phương sai nhiễu đo Lidar ToF (m^2)
    float R_baro;           // Phương sai nhiễu đo Áp kế BMP388 (m^2)
    float lidarFadeStart;   // Độ cao bắt đầu hòa trộn mềm Lidar -> Baro (m)
    float lidarAltMax;      // Trần độ cao tối đa tin cậy của Lidar (m)
    float lidarAltMin;      // Ngưỡng tối thiểu hợp lệ của Lidar (m)
    float maxTiltDeg;       // Giới hạn góc nghiêng tối đa cho phép Lidar (deg)
};

AltitudeKalmanParams params = {
    .Q_accel        = 0.005f, // Mặc định từ Config.h
    .R_lidar        = 0.002f, // Lidar cực kỳ chính xác (từng milimet)
    .R_baro         = 0.015f, // Mặc định từ Config.h (BMP388)
    .lidarFadeStart = 2.00f,  // Dưới 2.0m tin tưởng 100% Lidar MT-06
    .lidarAltMax    = 4.50f,  // Từ 2m đến 4.5m hòa trộn mượt sang Baro, trên 4.5m dùng Baro hoàn toàn
    .lidarAltMin    = 0.02f,  // 2cm (vùng mù của MT-06 chỉ 2cm!)
    .maxTiltDeg     = 30.0f   // Giới hạn góc nghiêng tối đa an toàn của AltHold: 30 độ
};

// =============================================================================
// BIẾN TRẠNG THÁI BỘ LỌC KALMAN 2D
// =============================================================================
float z_est = 0.0f; // Trạng thái 1: Độ cao ước lượng (m)
float v_est = 0.0f; // Trạng thái 2: Vận tốc leo ước lượng (m/s)

// Ma trận hiệp phương sai sai số P (2x2)
float P00 = 1.0f, P01 = 0.0f;
float P10 = 0.0f, P11 = 1.0f;

// Các biến mốc mặt đất và bias
float baro_bias = 0.0f;
float accel_z_bias = 0.0f;
bool  bias_done = false;
int   bias_samples = 0;
int   baro_samples = 0;

// Trạng thái hệ thống
bool isArmed = false;
bool lastArmed = false;
bool isPlotterMode = true; // true = Vẽ đồ thị Serial Plotter/Dashboard, false = In bảng Text

// Đo đạc & chu kỳ
uint32_t lastLoopTime = 0;
uint32_t lastPrintTime = 0;
float currentRoll = 0.0f;
float currentPitch = 0.0f;
float currentYaw = 0.0f;
float rawBaroAlt = 0.0f;
float cleanBaroAlt = 0.0f;
float cleanLidarAlt = 0.0f;
float currentAlpha = 0.0f;
float currentR = 0.015f;

// =============================================================================
// THUẬT TOÁN KALMAN 2D THÍCH NGHI (ADAPTIVE KALMAN 2D)
// =============================================================================
void kalmanReset() {
    z_est = 0.0f;
    v_est = 0.0f;
    P00 = 1.0f; P01 = 0.0f;
    P10 = 0.0f; P11 = 1.0f;
}

void kalmanPredict(float clean_accelZ, float dt) {
    // 1. Dự báo trạng thái
    z_est += (v_est * dt) + (0.5f * clean_accelZ * dt * dt);
    v_est += (clean_accelZ * dt);

    // 2. Dự báo ma trận hiệp phương sai P theo Q_accel
    P00 += dt * (P10 + P01) + (dt * dt * P11) + (params.Q_accel * dt);
    P01 += dt * P11;
    P10 += dt * P11;
    P11 += (params.Q_accel * dt);
}

void kalmanUpdate(float z_meas, float r_meas) {
    // 1. Sai lệch đo lường Innovation y
    float y = z_meas - z_est;

    // 2. Tính hệ số Kalman Gain K
    float S = P00 + r_meas;
    float K0 = P00 / S;
    float K1 = P10 / S;

    // 3. Hiệu chỉnh trạng thái
    z_est += K0 * y;
    v_est += K1 * y;

    // 4. Thu hẹp ma trận hiệp phương sai P
    float P00_temp = P00;
    float P01_temp = P01;
    P00 -= K0 * P00_temp;
    P01 -= K0 * P01_temp;
    P10 -= K1 * P00_temp;
    P11 -= K1 * P01_temp;

    // Ép đối xứng
    float P_sym = 0.5f * (P01 + P10);
    P01 = P_sym;
    P10 = P_sym;
}

// =============================================================================
// GIAO TIẾP DÒNG LỆNH (NON-BLOCKING SERIAL TUNING COMMANDS)
// =============================================================================
void printHelp() {
    Serial.println("\n========================================================");
    Serial.println("  HE THONG TUNING DUNG HOP KALMAN 2D: MT-06 + BARO");
    Serial.println("========================================================");
    Serial.println("  rl <val>   : Dat R_lidar noise (m^2)     [VD: rl 0.002]");
    Serial.println("  rb <val>   : Dat R_baro noise (m^2)      [VD: rb 0.015]");
    Serial.println("  qa <val>   : Dat Q_accel noise (m/s^2)   [VD: qa 0.005]");
    Serial.println("  fade <val> : Dat moc bat dau hoa tron (m) [VD: fade 2.0]");
    Serial.println("  max <val>  : Dat tran toi da Lidar (m)    [VD: max 4.5]");
    Serial.println("  arm        : Giat can ARM (Chot moc 0.00m mat dat)");
    Serial.println("  disarm     : Nha can Disarm");
    Serial.println("  reset      : Reset bo loc Kalman ve 0.00m");
    Serial.println("  mode       : Chuyen doi che do (Plotter <-> Text)");
    Serial.println("  p          : Xem toan bo thong so hien tai");
    Serial.println("  help       : Hien thi huong dan nay");
    Serial.println("========================================================\n");
}

void printCurrentParams() {
    Serial.println("\n--- BANG THONG SO KALMAN ALTITUDE & MT-06 DUAL-RX ---");
    Serial.printf("  Pad 1_TX (GPIO 1): %s | %u bytes\n", digitalRead(PIN_MT06_1) ? "HIGH (3.3V)" : "LOW (0V)", bytesOnPin1);
    Serial.printf("  Pad 2_RX (GPIO 2): %s | %u bytes\n", digitalRead(PIN_MT06_2) ? "HIGH (3.3V)" : "LOW (0V)", bytesOnPin2);
    Serial.printf("  Chan Active    : %s\n", activePin.c_str());
    Serial.printf("  Giao thuc MT-06: %s | Tan so: %.1f Hz | Tong goi: %u | Cuong do: %u\n", activeProtocol.c_str(), mt06PacketRateHz, totalLidarPackets, lastStrength);
    Serial.printf("  Q_accel        : %.5f m/s^2\n", params.Q_accel);
    Serial.printf("  R_lidar        : %.5f m^2\n", params.R_lidar);
    Serial.printf("  R_baro         : %.5f m^2\n", params.R_baro);
    Serial.printf("  Fade Start     : %.2f m\n", params.lidarFadeStart);
    Serial.printf("  Lidar Max Alt  : %.2f m\n", params.lidarAltMax);
    Serial.printf("  Trang thai ARM : %s\n", isArmed ? "ARMED (Dang bay)" : "DISARMED (Duoi dat)");
    Serial.printf("  Baro Ground Bias: %.3f m\n", baro_bias);
    Serial.println("-------------------------------------------------------\n");
}

void processCommand(const char* rawCmd) {
    String cmd = String(rawCmd);
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.startsWith("rl ")) {
        params.R_lidar = cmd.substring(3).toFloat();
        Serial.printf("[SET] R_lidar = %.5f\n", params.R_lidar);
    } else if (cmd.startsWith("rb ")) {
        params.R_baro = cmd.substring(3).toFloat();
        Serial.printf("[SET] R_baro = %.5f\n", params.R_baro);
    } else if (cmd.startsWith("qa ")) {
        params.Q_accel = cmd.substring(3).toFloat();
        Serial.printf("[SET] Q_accel = %.5f\n", params.Q_accel);
    } else if (cmd.startsWith("fade ")) {
        params.lidarFadeStart = cmd.substring(5).toFloat();
        Serial.printf("[SET] Lidar Fade Start = %.2f m\n", params.lidarFadeStart);
    } else if (cmd.startsWith("max ")) {
        params.lidarAltMax = cmd.substring(4).toFloat();
        Serial.printf("[SET] Lidar Max Alt = %.2f m\n", params.lidarAltMax);
    } else if (cmd.equalsIgnoreCase("arm")) {
        isArmed = true;
        Serial.println("[CMD] DA GAT CAN ARM -> CHOT MOC MAT DAT 0.00m!");
    } else if (cmd.equalsIgnoreCase("disarm")) {
        isArmed = false;
        Serial.println("[CMD] DA NHA CAN DISARM!");
    } else if (cmd.equalsIgnoreCase("reset")) {
        kalmanReset();
        Serial.println("[CMD] DA RESET KALMAN VE 0.00m!");
    } else if (cmd.equalsIgnoreCase("mode")) {
        isPlotterMode = !isPlotterMode;
        Serial.printf("[CMD] Che do hien thi: %s\n", isPlotterMode ? "PLOTTER (DO THI)" : "TEXT (BANG CHU)");
    } else if (cmd.equalsIgnoreCase("p")) {
        printCurrentParams();
    } else if (cmd.equalsIgnoreCase("help") || cmd.equals("?")) {
        printHelp();
    }
}

void handleSerialCommands() {
    static char cmdBuf[64];
    static uint8_t cmdIdx = 0;
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (cmdIdx > 0) {
                cmdBuf[cmdIdx] = '\0';
                processCommand(cmdBuf);
                cmdIdx = 0;
            }
        } else if (cmdIdx < sizeof(cmdBuf) - 1) {
            cmdBuf[cmdIdx++] = c;
        }
    }
}

// =============================================================================
// SETUP
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n\n========================================================");
    Serial.println("  KHOI DONG HE THONG TEST DUNG HOP DO CAO KALMAN 2D");
    Serial.println("  (CAM BIEN TOF LASER MT-06 6M - DUAL-RX MONITOR)");
    Serial.println("========================================================");

    // 1. Khoi tao I2C cho Baro BMP388
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(400000);

    if (!baro.init(I2C_SDA_PIN, I2C_SCL_PIN, BMP388_I2C_ADDRESS)) {
        Serial.println("[ERROR] Khong tim thay BMP388! Kiem tra day I2C.");
    } else {
        Serial.println("[OK] Da khoi tao BMP388 thanh cong.");
    }

    // 2. Khoi tao SPI cho IMU ICM20602
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    if (!imu.begin()) {
        Serial.println("[ERROR] Khong tim thay ICM20602! Kiem tra SPI.");
    } else {
        Serial.println("[OK] Da khoi tao ICM20602 thanh cong.");
    }

    // 3. Khoi tao UART Kep (Dual-RX Monitor):
    // Serial1 nghe tren GPIO 1, Serial2 nghe tren GPIO 2 (Passive Listen: txPin = -1)
    // Triet tieu 100% hien tuong nguon ky sinh (Phantom Power)!
    pinMode(PIN_MT06_1, INPUT_PULLUP);
    pinMode(PIN_MT06_2, INPUT_PULLUP);

    Serial1.setRxBufferSize(2048);
    Serial2.setRxBufferSize(2048);

    Serial1.begin(MT06_BAUDRATE, SERIAL_8N1, PIN_MT06_1, -1);
    Serial2.begin(MT06_BAUDRATE, SERIAL_8N1, PIN_MT06_2, -1);

    Serial.println("[OK] Da khoi tao DUAL-RX Monitor MT-06:");
    Serial.println("     - Serial1 dang nghe tren GPIO 1 (Pad 1_TX)");
    Serial.println("     - Serial2 dang nghe tren GPIO 2 (Pad 2_RX)");

    // 4. Nap calibration IMU tu NVS Flash
    prefs.begin("calib", true);
    float ax = prefs.getFloat("ax", 0.0f);
    float ay = prefs.getFloat("ay", 0.0f);
    float az = prefs.getFloat("az", 0.0f);
    imu.setAccelBias(ax, ay, az);
    prefs.end();
    Serial.println("[OK] Da nap thong so hieu chuan Accel tu NVS.");

    printHelp();
    printCurrentParams();

    lastLoopTime = micros();
}

// =============================================================================
// LOOP CHÍNH (CHẠY 500Hz)
// =============================================================================
void loop() {
    // 1. Xu ly lenh tu Serial Monitor / Web Dashboard (Non-blocking)
    handleSerialCommands();

    // 2. Tinh dt chu ky
    uint32_t nowMicros = micros();
    float dt = (nowMicros - lastLoopTime) / 1000000.0f;
    lastLoopTime = nowMicros;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.002f; // Bao ve dt

    // 3. Doc cam bien IMU (500Hz)
    ICM20602_Data imuData = imu.readAll();

    // Uoc luong goc nghieng Roll/Pitch de bu goc tia Lidar
    attitude.update(imuData.gyroX, imuData.gyroY, imuData.gyroZ,
                    imuData.accelX, imuData.accelY, imuData.accelZ,
                    0.0f, 0.0f, 0.0f, dt);
    currentRoll  = attitude.getRoll();
    currentPitch = attitude.getPitch();

    // 4. Doc can tat ca byte tu MT-06 qua ca 2 cong Serial1 (GPIO 1) va Serial2 (GPIO 2)
    while (Serial1.available()) {
        uint8_t c = Serial1.read();
        parseMT06Byte(c, 1);
    }
    while (Serial2.available()) {
        uint8_t c = Serial2.read();
        parseMT06Byte(c, 2);
    }

    // Fail-safe Watchdog: Qua 150ms khong co goi tin moi -> huy hop le Lidar
    if (millis() - lastLidarPacketMs > 150) {
        isLidarRawValid = false;
    }

    // Tinh tan so nhan goi tin MT-06 (Hz) dinh ky moi 500ms
    uint32_t nowMs = millis();
    if (nowMs - lastMt06RateCheckMs >= 500) {
        mt06PacketRateHz = (float)mt06PacketCounter * 1000.0f / (float)(nowMs - lastMt06RateCheckMs);
        mt06PacketCounter = 0;
        lastMt06RateCheckMs = nowMs;
    }

    // 5. Doc cam bien Ap ke BMP388 (50Hz)
    static uint32_t lastBaroRead = 0;
    bool hasNewBaro = false;
    if (millis() - lastBaroRead >= 20) {
        lastBaroRead = millis();
        float bAlt = 0.0f;
        if (baro.readAltitude(bAlt)) {
            rawBaroAlt = bAlt;
            hasNewBaro = true;
        }
    }

    // -------------------------------------------------------------------------
    // GIAI ĐOẠN KHỞI TẠO BIAS BAN ĐẦU (1 GIÂY ĐẦU TIÊN KHI BẬT NGUỒN)
    // -------------------------------------------------------------------------
    if (!bias_done) {
        accel_z_bias += imuData.accelZ;
        bias_samples++;

        if (hasNewBaro) {
            baro_bias += rawBaroAlt;
            baro_samples++;
        }

        if (bias_samples >= 500) {
            accel_z_bias /= (float)bias_samples;
            if (baro_samples > 0) baro_bias /= (float)baro_samples;
            bias_done = true;
            kalmanReset();
            Serial.println("[OK] Da lay mau khoi tao Bias ban dau xong!");
        }
        return;
    }

    // -------------------------------------------------------------------------
    // BÙ TRỪ GÓC NGHIÊNG HÌNH HỌC CHO TIA LASER LIDAR MT-06
    // Z_lidar = d * cos(Roll) * cos(Pitch)
    // -------------------------------------------------------------------------
    float rollRad  = currentRoll  * (PI / 180.0f);
    float pitchRad = currentPitch * (PI / 180.0f);
    float cRoll  = cosf(rollRad),   sRoll  = sinf(rollRad);
    float cPitch = cosf(pitchRad), sPitch = sinf(pitchRad);
    float cosTilt = cRoll * cPitch;
    if (cosTilt < 0.866f) cosTilt = 0.866f; // Gioi han goc nghieng toi da 30 do (cos(30°) = 0.866)

    cleanLidarAlt = rawLidarM * cosTilt;
    bool isTiltSafe = (fabsf(currentRoll) <= params.maxTiltDeg) && 
                      (fabsf(currentPitch) <= params.maxTiltDeg);

    bool isLidarHealthy = isTiltSafe && isLidarRawValid && 
                         (cleanLidarAlt >= params.lidarAltMin) && 
                         (cleanLidarAlt <= params.lidarAltMax);

    // -------------------------------------------------------------------------
    // PHÁT HIỆN KHOẢNH KHẮC GẠT CẦN ARM (DISARMED -> ARMED)
    // -------------------------------------------------------------------------
    if (!lastArmed && isArmed) {
        if (isLidarHealthy) {
            baro_bias = rawBaroAlt - cleanLidarAlt;
        } else {
            baro_bias = rawBaroAlt;
        }
        kalmanReset();
        Serial.println("[AltHold] KHOANH KHAC ARM: Da chot moc mat dat 0.00m (Lidar + Baro)!");
    }
    lastArmed = isArmed;

    // Khi chua ARM (Disarmed tren mat dat): Tu dong neo moc Baro theo Lidar de khong bi troi nhiet!
    if (!isArmed && isLidarHealthy && cleanLidarAlt < params.lidarFadeStart) {
        float target_bias = rawBaroAlt - cleanLidarAlt;
        baro_bias += 0.02f * (target_bias - baro_bias); // Loc muot bias
    }

    cleanBaroAlt = rawBaroAlt - baro_bias;

    // -------------------------------------------------------------------------
    // BƯỚC 1: QUY ĐỔI GIA TỐC 3D VỀ TRỤC TRÁI ĐẤT & KHỬ 100% TRỌNG LỰC KHI NGHIÊNG
    // accZ_Earth = -sin(Pitch)*ax + sin(Roll)*cos(Pitch)*ay + cos(Roll)*cos(Pitch)*az
    // Triet tieu hoan toan hien tuong tut van toc Vz am va roi do cao khi drone nghieng!
    // -------------------------------------------------------------------------
    float accZ_Earth = -sPitch * imuData.accelX + sRoll * cPitch * imuData.accelY + cRoll * cPitch * imuData.accelZ;
    float clean_accelZ = (accZ_Earth - 1.0f) * 9.80665f; // Don vi: m/s^2 (0.0 khi dung yen du nghieng bat ky goc nao!)
    kalmanPredict(clean_accelZ, dt);

    // -------------------------------------------------------------------------
    // BƯỚC 2: HÒA TRỘN MỀM ALPHA BLENDING & KALMAN UPDATE
    // -------------------------------------------------------------------------
    float z_meas = cleanBaroAlt;
    float r_meas = params.R_baro;
    currentAlpha = 0.0f; // 0.0 = 100% Baro, 1.0 = 100% Lidar

    if (isLidarHealthy) {
        if (cleanLidarAlt < params.lidarFadeStart) {
            // Tang thap (< 2.0m): 100% Lidar
            currentAlpha = 1.0f;
            z_meas = cleanLidarAlt;
            r_meas = params.R_lidar;
        } else {
            // Vung chuyen tiep (2.0m - 4.5m): Hoa tron tuyen tinh Alpha Blending
            currentAlpha = (params.lidarAltMax - cleanLidarAlt) / (params.lidarAltMax - params.lidarFadeStart);
            currentAlpha = constrain(currentAlpha, 0.0f, 1.0f);
            z_meas = currentAlpha * cleanLidarAlt + (1.0f - currentAlpha) * cleanBaroAlt;
            r_meas = currentAlpha * params.R_lidar + (1.0f - currentAlpha) * params.R_baro;
        }
    }

    currentR = r_meas;

    // Cap nhat Kalman khi co du lieu moi tu cam bien:
    // Gioi han 30 do ap dung cho ca Lidar va Baro!
    // Khi nghieng > 30 do: Ca Lidar va Baro deu khong cap nhat nhieu, Kalman chay du bao quan tinh IMU
    if (isTiltSafe && (hasNewBaro || isLidarHealthy)) {
        kalmanUpdate(z_meas, r_meas);
    }

    // -------------------------------------------------------------------------
    // XUẤT DỮ LIỆU ĐỒ THỊ (SERIAL PLOTTER HOẶC WEB DASHBOARD) @ 50Hz (20ms)
    // -------------------------------------------------------------------------
    if (millis() - lastPrintTime >= 20) {
        lastPrintTime = millis();

        if (isPlotterMode) {
            // Dinh dang du lieu cho Serial Plotter & Web Dashboard:
            // Kalman_Fused : Do cao uoc luong dung hop sieu sach
            // Lidar_Raw    : Do cao Lidar (hien 0.000 khi mat tin hieu hoac qua goc nghieng)
            // Baro_Raw     : Do cao Ap ke sau khi tru moc bias
            // Velocity_Z   : Van toc leo/ha thang dung (m/s)
            // Alpha        : Ty le hoa tron (1.0 = Lidar, 0.0 = Baro)
            // MT06_Hz      : Tan so luong goi tin MT-06 (Hz)
            // MT06_B1      : Tong so byte nhan tren GPIO 1
            // MT06_B2      : Tong so byte nhan tren GPIO 2
            // Dong thoi xuat MTF_Hz, MTF_B1, MTF_B2 de tuong thich dashboard cu
            Serial.printf("Kalman_Fused:%.3f Lidar_Raw:%.3f Baro_Raw:%.3f Velocity_Z:%.3f Alpha:%.2f MT06_Hz:%.1f MT06_B1:%u MT06_B2:%u MTF_Hz:%.1f MTF_B1:%u MTF_B2:%u\n",
                          z_est, 
                          isLidarHealthy ? cleanLidarAlt : 0.0f, 
                          cleanBaroAlt, 
                          v_est, 
                          currentAlpha,
                          mt06PacketRateHz,
                          bytesOnPin1,
                          bytesOnPin2,
                          mt06PacketRateHz,
                          bytesOnPin1,
                          bytesOnPin2);
        } else {
            // Che do Text Dashboard (10Hz)
            static uint32_t lastTextPrint = 0;
            if (millis() - lastTextPrint >= 100) {
                lastTextPrint = millis();
                Serial.printf("[ALT] Kalman:%+6.3fm | VelZ:%+5.2fm/s || Lidar:%+5.2fm (%s - Str:%u) | Baro:%+5.2fm || Alpha:%.2f | R:%.4f | ARM:%d\n",
                              z_est, v_est,
                              isLidarHealthy ? cleanLidarAlt : 0.0f,
                              isLidarHealthy ? "OK" : "NO",
                              lastStrength,
                              cleanBaroAlt,
                              currentAlpha, currentR, isArmed ? 1 : 0);
            }
        }
    }

    delayMicroseconds(500); // Giu nhip vong lap khoang 500Hz
}
