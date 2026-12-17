/*
  =============================================================================
  TEST BENCH ĐỘC LẬP: ĐO HIỆU NĂNG ĐỊNH THỜI FREERTOS 2 NHÂN (500 Hz)
  =============================================================================
  Mục đích:
    - Kiểm chứng định lượng mục tiêu M4 (RTOS 500 Hz trên ESP32-S3) hoàn toàn
      độc lập, KHÔNG chỉnh sửa mã nguồn bay chính FC_esp32_s3.ino hay src/.
    - Khóa cứng 4 chân ESC ở mức an toàn 1000 µs (KHÔNG bao giờ quay động cơ).
    - Chạy đồng thời ĐÚNG 7 tác vụ FreeRTOS trên 2 nhân giống hệ thống bay thật:
        * Core 1 (Nhân điều khiển bay):
            1. Task_ReadIMU (Pri 6, 1000 Hz): Đọc thật ICM-20602 qua SPI 10 MHz,
               trung bình 2 mẫu -> đánh thức đồng bộ Task_FlightControl ở 500 Hz.
            2. Task_FlightControl (Pri 5, 500 Hz): Chạy thật ESEKF 6 trạng thái,
               3x LPF PT1, xoay gia tốc NED, Kalman 2D độ cao, cặp Kalman 3 trạng
               thái XY, bộ điều khiển Cascade-PID 3 trục và bộ trộn chữ X.
        * Core 0 (Nhân ngoại vi & truyền thông):
            3. Task_ReadI2C_Sensors (Pri 4, 100 Hz QMC5883P + 50 Hz BMP388)
            4. Task_ReadRC          (Pri 4, 250 Hz UART1 CRSF)
            5. Task_ReadGPS         (Pri 4,  50 Hz UART2 GPS)
            6. Task_ReadMT06        (Pri 4, 100 Hz UART0 MT-06)
            7. Task_Telemetry_Bench (Pri 1,  50 Hz phát gói ESP-NOW thật qua Wi-Fi
               + in đúng 1 dòng CSV thống kê mỗi giây sang USB Serial 115200 bps).
    - Đo thời gian bằng esp_timer_get_time() (độ phân giải 1 µs) trên Core 1;
      toàn bộ sắp xếp P95 và in Serial được đẩy sang Core 0 để KHÔNG gây nhiễu
      vòng lặp 500 Hz.

  Cách sử dụng:
    1. Mở tệp này trong Arduino IDE -> Chọn board ESP32S3 Dev Module -> Upload.
    2. Đóng Serial Monitor (nếu đang mở) rồi chạy trên máy tính:
         python Test_RTOS_500Hz/capture_and_plot_rtos.py
       (Hoặc mở Serial Monitor 115200 bps để xem trực tiếp từng giây).
  =============================================================================
*/

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <math.h>
#include <algorithm>

// Nhúng trực tiếp các module thật từ ../src/ (không sửa bất kỳ file gốc nào)
#include "../src/config/Config.h"
#include "../src/control/Filters.h"
#include "../src/sensors/ICM20602.cpp"
#include "../src/sensors/Baro_BMP388.cpp"
#include "../src/sensors/QMC5883P.cpp"
#include "../src/sensors/Range_MT06.cpp"
#include "../src/estimation/ESEKF_Attitude.cpp"
#include "../src/estimation/Kalman2D_Altitude.cpp"
#include "../src/estimation/Kalman2D_Position.cpp"
#include "../src/system/SensorManager.cpp"

// ============================================================================
// ĐỐI TƯỢNG PHẦN CỨNG & THUẬT TOÁN THẬT
// ============================================================================
static ICM20602           benchImu(ICM_CS_PIN);
static Baro_BMP388        benchBaro;
static QMC5883P           benchCompass;
static ESEKF_Attitude     benchEkf;
static Kalman2D_Altitude  benchKalmanZ(Q_ACCEL_Z_NOISE, R_BARO_NOISE);
static Kalman2D_Position  benchKalmanX(Q_ACCEL_XY_NOISE, R_GPS_POS_NOISE, R_GPS_VEL_NOISE);
static Kalman2D_Position  benchKalmanY(Q_ACCEL_XY_NOISE, R_GPS_POS_NOISE, R_GPS_VEL_NOISE);

static bool hasBaro    = false;
static bool hasCompass = false;
static bool hasEspNow  = false;

static TaskHandle_t hTaskImu  = NULL;
static TaskHandle_t hTaskFc   = NULL;

// ============================================================================
// BỘ ĐỆM ĐO HIỆU NĂNG 500 MẪU / GIÂY (DOUBLE BUFFER CORE 1 -> CORE 0)
// ============================================================================
static constexpr uint16_t WINDOW_SAMPLES = 500; // Đúng 1,0 giây ở 500 Hz

struct BenchWindow {
    uint32_t seqSec;
    uint16_t count;
    uint16_t dtUs[WINDOW_SAMPLES];
    uint16_t execUs[WINDOW_SAMPLES];
    uint32_t missGt2500;
    uint32_t missGt3000;
    uint32_t imuTicks;
};

static BenchWindow winBuf[2];
static volatile uint8_t  activeIdx     = 0;
static volatile int8_t   readyIdx      = -1;
static volatile uint32_t imuCycleCount = 0;

// Gói ESP-NOW mô phỏng đúng kích thước gói Telemetry (~56 byte)
struct __attribute__((packed)) BenchTelemetryPkg {
    uint8_t  msgType;
    uint32_t timestamp;
    float    vals[12];
};

// ============================================================================
// AN TOÀN TUYỆT ĐỐI: KHÓA CỨNG 4 ESC Ở 1000 µs (KHÔNG BAO GIỜ QUAY ĐỘNG CƠ)
// ============================================================================
static void lockEscSafe1000us() {
    ledcAttach(MOTOR1_PIN, 400, 14);
    ledcAttach(MOTOR2_PIN, 400, 14);
    ledcAttach(MOTOR3_PIN, 400, 14);
    ledcAttach(MOTOR4_PIN, 400, 14);
    uint32_t minDuty = (uint32_t)(1000 * 6.5536f);
    ledcWrite(MOTOR1_PIN, minDuty);
    ledcWrite(MOTOR2_PIN, minDuty);
    ledcWrite(MOTOR3_PIN, minDuty);
    ledcWrite(MOTOR4_PIN, minDuty);
}

// Hàm căn bậc hai giống hệt FlightController::sqrtController()
static inline float benchSqrtCtrl(float err, float kp, float accelMax) {
    float linDist = accelMax / (kp * kp);
    if (fabsf(err) <= linDist) return err * kp;
    float s = (err > 0.0f) ? 1.0f : -1.0f;
    return s * sqrtf(2.0f * accelMax * (fabsf(err) - 0.5f * linDist));
}

// ============================================================================
// CORE 1 — TASK 1: ĐỌC CẢM BIẾN QUÁN TÍNH ICM-20602 Ở 1000 Hz (PRI 6)
// ============================================================================
static void BenchTask_ReadIMU(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t samplePhase = 0;
    ICM20602_Data prev = {0, 0, 0, 0, 0, 0, 0};

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1)); // 1000 Hz cứng trên Core 1
        ICM20602_Data cur = benchImu.readAll();
        imuCycleCount++;

        if (samplePhase == 0) {
            prev = cur;
            sensorManager.updateIMU(cur.accelX, cur.accelY, cur.accelZ,
                                    cur.gyroX,  cur.gyroY,  cur.gyroZ, millis());
            samplePhase = 1;
        } else {
            sensorManager.updateIMU(0.5f * (prev.accelX + cur.accelX),
                                    0.5f * (prev.accelY + cur.accelY),
                                    0.5f * (prev.accelZ + cur.accelZ),
                                    0.5f * (prev.gyroX  + cur.gyroX),
                                    0.5f * (prev.gyroY  + cur.gyroY),
                                    0.5f * (prev.gyroZ  + cur.gyroZ), millis());
            samplePhase = 0;
            if (hTaskFc != NULL) {
                xTaskNotify(hTaskFc, 1, eSetValueWithOverwrite);
            }
        }
    }
}

// ============================================================================
// CORE 1 — TASK 2: VÒNG ĐIỀU KHIỂN BAY THỜI GIAN THỰC 500 Hz (PRI 5)
// ============================================================================
static void BenchTask_FlightControl(void *pvParameters) {
    SystemData sys;
    LowPassFilterPT1 lpfAx, lpfAy, lpfAz, lpfDRoll, lpfDPitch;

    // Trạng thái PID nối tầng mô phỏng đủ tải tính toán 100% như lúc đang bay
    float iRoll = 0.0f, iPitch = 0.0f, iYaw = 0.0f;
    float preGx = 0.0f, preGy = 0.0f, preGz = 0.0f;
    volatile float dummyMixerSink = 0.0f; // Tránh compiler tối ưu bỏ phép tính PID

    // Chờ la bàn khởi tạo tối đa 1 giây rồi init ESEKF
    uint32_t tWait = millis();
    while (millis() - tWait < 1000) {
        sensorManager.readData(sys);
        float mn = sqrtf(sys.magX * sys.magX + sys.magY * sys.magY + sys.magZ * sys.magZ);
        if (mn > 50.0f) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    benchEkf.initAttitude(sys.accelX, sys.accelY, sys.accelZ,
                          sys.magX,   sys.magY,   sys.magZ, 0.0f);
    ulTaskNotifyTake(pdTRUE, 0);

    int64_t  prevStartUs = 0;
    uint32_t secCounter  = 0;
    uint16_t idxInWin    = 0;
    uint32_t lastImuSnap = imuCycleCount;
    uint16_t gpsUpdateDiv = 0;
    bool     warmupDone  = false;
    uint16_t warmupCnt   = 0;

    BenchWindow *w = &winBuf[activeIdx];
    w->missGt2500 = 0;
    w->missGt3000 = 0;

    while (1) {
        // 1. Chờ xung đánh thức 500 Hz từ Task_ReadIMU
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(3));
        int64_t tStartUs = esp_timer_get_time();

        float dt = 0.002f;
        uint32_t dtUs = 2000;
        if (prevStartUs > 0) {
            int64_t diff = tStartUs - prevStartUs;
            dtUs = (diff > 0 && diff < 65535) ? (uint32_t)diff : 65535;
            dt = diff * 1e-6f;
            if (dt > 0.05f || dt <= 0.0f) dt = 0.002f;
        }
        prevStartUs = tStartUs;

        // 2. Đọc dữ liệu cảm biến qua Spinlock (y hệt firmware chính)
        sensorManager.readData(sys);

        // 3. Chạy thật ESEKF 6 trạng thái + LPF PT1 55 Hz + Update Accel/Mag
        benchEkf.predict(sys.gyroX * DEG_TO_RAD, sys.gyroY * DEG_TO_RAD, sys.gyroZ * DEG_TO_RAD, dt);

        lpfAx.setCutoffFrequency(55.0f, dt);
        lpfAy.setCutoffFrequency(55.0f, dt);
        lpfAz.setCutoffFrequency(55.0f, dt);
        float ax = lpfAx.update(sys.accelX);
        float ay = lpfAy.update(sys.accelY);
        float az = lpfAz.update(sys.accelZ);
        benchEkf.updateAccel(ax, ay, az);

        if (sys.magValid) {
            benchEkf.updateMag(sys.magX, sys.magY, sys.magZ, sys.gyroZ, sys.magTimestamp);
        }

        float rollDeg = 0.0f, pitchDeg = 0.0f, yawDeg = 0.0f;
        benchEkf.getEulerDeg(rollDeg, pitchDeg, yawDeg);

        // 4. Xoay gia tốc Body -> NED + cập nhật Kalman Z & cặp Kalman XY
        float rRad = rollDeg * DEG_TO_RAD, pRad = pitchDeg * DEG_TO_RAD, yRad = yawDeg * DEG_TO_RAD;
        float cR = cosf(rRad), sR = sinf(rRad);
        float cP = cosf(pRad), sP = sinf(pRad);
        float cY = cosf(yRad), sY = sinf(yRad);

        float accFwd   = (cP * ax + sR * sP * ay + cR * sP * az) * 9.81f;
        float accRight = (-cR * ay + sR * az) * 9.81f;
        float accN     = accFwd * cY - accRight * sY;
        float accE     = accFwd * sY + accRight * cY;
        float accZ     = ((-sP * ax + sR * cP * ay + cR * cP * az) - 1.0f) * 9.81f;

        benchKalmanZ.predict(accZ, dt);
        if (sys.lidarValid && sys.lidarAltitude >= LIDAR_ALT_MIN && sys.lidarAltitude <= LIDAR_ALT_MAX) {
            float hTof = sys.lidarAltitude * cR * cP;
            benchKalmanZ.update(hTof, R_LIDAR_NOISE);
        } else {
            benchKalmanZ.update(sys.altitudeBaro, R_BARO_NOISE);
        }

        benchKalmanX.predict(accN, dt);
        benchKalmanY.predict(accE, dt);
        if (++gpsUpdateDiv >= 50) { // Cập nhật GPS 10 Hz
            gpsUpdateDiv = 0;
            benchKalmanX.update(0.0f, sys.gpsVelocityN);
            benchKalmanY.update(0.0f, sys.gpsVelocityE);
        }

        // 5. Chạy đủ tải Cascade-PID 3 trục + Angle Boost + Bộ trộn chữ X (KHÔNG xuất ra động cơ!)
        float bx, by, bz;
        benchEkf.getGyroBias(bx, by, bz);
        float gx = sys.gyroX - bx * (180.0f / PI);
        float gy = sys.gyroY - by * (180.0f / PI);
        float gz = sys.gyroZ - bz * (180.0f / PI);

        float rateSpRoll  = benchSqrtCtrl(0.0f - rollDeg,  3.0f, 300.0f);
        float rateSpPitch = benchSqrtCtrl(0.0f - pitchDeg, 3.0f, 300.0f);
        float rateSpYaw   = benchSqrtCtrl(0.0f - yawDeg,   3.0f, 180.0f);

        float errR = rateSpRoll - gx;
        float errP = rateSpPitch - gy;
        float errY = rateSpYaw - gz;
        iRoll  = constrain(iRoll  + 1.00f * errR * dt, -350.0f, 350.0f);
        iPitch = constrain(iPitch + 1.00f * errP * dt, -350.0f, 350.0f);
        iYaw   = constrain(iYaw   + 1.00f * errY * dt, -120.0f, 120.0f);

        lpfDRoll.setCutoffFrequency(5.4f, dt);
        lpfDPitch.setCutoffFrequency(5.4f, dt);
        float dR = lpfDRoll.update((gx - preGx) / dt);
        float dP = lpfDPitch.update((gy - preGy) / dt);
        float dY = (gz - preGz) / dt;
        preGx = gx; preGy = gy; preGz = gz;

        float uRoll  = 1.8f * errR + iRoll  - 0.015f * dR;
        float uPitch = 1.8f * errP + iPitch - 0.015f * dP;
        float uYaw   = 1.8f * errY + iYaw   - 0.050f * dY;
        float uThr   = 1450.0f / fmaxf(cR * cP, 0.70f);
        float m1 = uThr - uRoll - uPitch + uYaw;
        float m2 = uThr + uRoll + uPitch + uYaw;
        float m3 = uThr + uRoll - uPitch - uYaw;
        float m4 = uThr - uRoll + uPitch - uYaw;
        dummyMixerSink = m1 + m2 + m3 + m4; // Giữ phép tính không bị tối ưu hóa

        // 6. Ghi kết quả ước lượng qua Spinlock (y hệt bước 7 firmware chính)
        sensorManager.updateEstimations(rollDeg, pitchDeg, yawDeg, benchKalmanZ.getAltitude());

        int64_t tEndUs = esp_timer_get_time();
        uint32_t execUs = (uint32_t)(tEndUs - tStartUs);

        // Bỏ qua 1 giây đầu tiên (500 mẫu warm-up) sau khởi động
        if (!warmupDone) {
            if (++warmupCnt >= WINDOW_SAMPLES) {
                warmupDone = true;
                lastImuSnap = imuCycleCount;
            }
            continue;
        }

        // 7. Lưu vào bộ đệm thống kê (0 lần gọi Serial trên Core 1!)
        w->dtUs[idxInWin]   = (uint16_t)min<uint32_t>(dtUs, 65535);
        w->execUs[idxInWin] = (uint16_t)min<uint32_t>(execUs, 65535);
        if (dtUs > 2500) w->missGt2500++;
        if (dtUs > 3000) w->missGt3000++;
        idxInWin++;

        if (idxInWin >= WINDOW_SAMPLES) {
            secCounter++;
            w->seqSec   = secCounter;
            w->count    = WINDOW_SAMPLES;
            uint32_t curImu = imuCycleCount;
            w->imuTicks = curImu - lastImuSnap;
            lastImuSnap = curImu;

            // Đổi buffer đôi và báo Core 0 xử lý P95 + in CSV
            readyIdx  = activeIdx;
            activeIdx = 1 - activeIdx;
            w = &winBuf[activeIdx];
            w->missGt2500 = 0;
            w->missGt3000 = 0;
            idxInWin = 0;
        }
    }
}

// ============================================================================
// CORE 0 — CÁC TÁC VỤ NGOẠI VI & TRUYỀN THÔNG (GIỐNG ĐÚNG 5 TASK CORE 0 THẬT)
// ============================================================================
static void BenchTask_ReadI2C(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t cycle = 0;
    while (1) {
        if (hasCompass) {
            QMC5883P_Data mag = benchCompass.readCalibrated();
            sensorManager.updateCompass(mag.x, mag.y, mag.z, millis(), mag.valid);
        }
        if (hasBaro && (cycle % 2 == 0)) {
            float alt = 0.0f;
            if (benchBaro.readAltitude(alt)) {
                sensorManager.updateBaro(alt, millis());
            }
        }
        cycle++;
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10)); // 100 Hz
    }
}

static void BenchTask_ReadRC(void *pvParameters) {
    while (1) {
        while (Serial1.available()) (void)Serial1.read();
        vTaskDelay(pdMS_TO_TICKS(4)); // 250 Hz
    }
}

static void BenchTask_ReadGPS(void *pvParameters) {
    while (1) {
        while (Serial2.available()) (void)Serial2.read();
        vTaskDelay(pdMS_TO_TICKS(20)); // 50 Hz
    }
}

static void BenchTask_ReadMT06(void *pvParameters) {
    while (1) {
        rangeMT06.update();
        sensorManager.updateLidar(rangeMT06.getDistance(), rangeMT06.isValid(), millis());
        vTaskDelay(pdMS_TO_TICKS(10)); // 100 Hz
    }
}

static void BenchTask_TelemetryAndLog(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t gcsMac[] = GCS_MAC_ADDRESS;
    BenchTelemetryPkg pkt = {};
    SystemData sys;
    uint16_t jitSorted[WINDOW_SAMPLES];
    uint16_t execSorted[WINDOW_SAMPLES];

    Serial.println("# [READY] BAT DAU DO HIEU NANG DINH THOI FREERTOS 500 Hz (7 TASK / 2 CORE)");
    Serial.println("sec,n_cycles,imu_hz,dt_avg_us,dt_min_us,dt_max_us,jit_avg_us,jit_p95_us,jit_max_us,exec_avg_us,exec_p95_us,exec_max_us,cpu1_load_pct,miss_gt2500,miss_gt3000");

    while (1) {
        // 1. Phát gói ESP-NOW thật 50 Hz trên Core 0 để mô phỏng đầy đủ nhiễu ngắt Wi-Fi
        if (hasEspNow) {
            sensorManager.readData(sys);
            pkt.msgType   = 2;
            pkt.timestamp = millis();
            pkt.vals[0]   = sys.estimatedRoll;
            pkt.vals[1]   = sys.estimatedPitch;
            pkt.vals[2]   = sys.estimatedYaw;
            pkt.vals[3]   = sys.estimatedAltitude;
            esp_now_send(gcsMac, (uint8_t *)&pkt, sizeof(pkt));
        }

        // 2. Nếu Core 1 vừa hoàn tất 1 giây (500 mẫu) -> tính P95 & in 1 dòng CSV trên Core 0
        int8_t rIdx = readyIdx;
        if (rIdx >= 0) {
            readyIdx = -1;
            const BenchWindow &bw = winBuf[rIdx];

            uint64_t sumDt = 0, sumJit = 0, sumExec = 0;
            uint16_t minDt = 65535, maxDt = 0;
            uint16_t maxJit = 0, maxExec = 0;

            for (uint16_t i = 0; i < bw.count; i++) {
                uint16_t d = bw.dtUs[i];
                uint16_t e = bw.execUs[i];
                uint16_t j = (d >= 2000) ? (d - 2000) : (2000 - d);
                sumDt   += d;
                sumJit  += j;
                sumExec += e;
                if (d < minDt) minDt = d;
                if (d > maxDt) maxDt = d;
                if (j > maxJit) maxJit = j;
                if (e > maxExec) maxExec = e;
                jitSorted[i]  = j;
                execSorted[i] = e;
            }

            std::sort(jitSorted,  jitSorted  + bw.count);
            std::sort(execSorted, execSorted + bw.count);
            uint16_t idx95  = (uint16_t)((bw.count * 95) / 100);
            uint16_t jitP95 = jitSorted[idx95];
            uint16_t excP95 = execSorted[idx95];

            float dtAvg   = (float)sumDt   / bw.count;
            float jitAvg  = (float)sumJit  / bw.count;
            float execAvg = (float)sumExec / bw.count;
            float loadPct = (execAvg / 2000.0f) * 100.0f;

            Serial.printf("%lu,%u,%lu,%.2f,%u,%u,%.2f,%u,%u,%.2f,%u,%u,%.2f,%lu,%lu\n",
                          (unsigned long)bw.seqSec,
                          (unsigned)bw.count,
                          (unsigned long)bw.imuTicks,
                          dtAvg, minDt, maxDt,
                          jitAvg, jitP95, maxJit,
                          execAvg, excP95, maxExec,
                          loadPct,
                          (unsigned long)bw.missGt2500,
                          (unsigned long)bw.missGt3000);
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20)); // 50 Hz
    }
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
    // 1. An toàn tối đa: khóa ESC ở 1000 µs ngay khi cấp nguồn
    lockEscSafe1000us();

    Serial.begin(115200);
    delay(1200);
    Serial.println("\n# === TEST_RTOS_500HZ: KHOI DONG PHAN CUNG ===");

    // 2. Khởi tạo Wi-Fi + ESP-NOW phát 50 Hz (giống hệ thống thật)
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    if (esp_now_init() == ESP_OK) {
        esp_now_peer_info_t peer = {};
        uint8_t gcsMac[] = GCS_MAC_ADDRESS;
        memcpy(peer.peer_addr, gcsMac, 6);
        peer.channel = 0;
        peer.encrypt = false;
        if (esp_now_add_peer(&peer) == ESP_OK) {
            hasEspNow = true;
            Serial.println("# [OK] ESP-NOW 50 Hz da bat.");
        }
    }

    // 3. Khởi tạo các bus & cảm biến thật
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    delay(80);
    if (!benchImu.begin()) {
        Serial.println("# [ERROR] Khong tim thay ICM-20602 tren SPI! Kiem tra nguon/day.");
        while (1) delay(500);
    }
    Serial.println("# [OK] ICM-20602 SPI 10 MHz: OK");

    hasBaro = benchBaro.init(I2C_SDA_PIN, I2C_SCL_PIN, BMP388_I2C_ADDRESS);
    Wire.setTimeOut(50);
    Serial.printf("# [%s] BMP388 I2C\n", hasBaro ? "OK" : "SKIP");

    hasCompass = benchCompass.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Serial.printf("# [%s] QMC5883P I2C\n", hasCompass ? "OK" : "SKIP");

    rangeMT06.init(MT06_PIN_1, MT06_PIN_2, MT06_BAUDRATE);
    Serial1.begin(CRSF_BAUDRATE, SERIAL_8N1, RC_RX_PIN, RC_TX_PIN);
    Serial2.begin(GPS_BAUDRATE, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

    sensorManager.init();

    // 4. Khởi tạo ĐÚNG 7 TÁC VỤ FREERTOS TRÊN 2 NHÂN NHƯ FIRMWARE CHÍNH
    xTaskCreatePinnedToCore(BenchTask_ReadI2C,         "I2C_Sensors", 4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(BenchTask_ReadRC,          "RC",          4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(BenchTask_ReadGPS,         "GPS",         4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(BenchTask_ReadMT06,        "MT06",        4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(BenchTask_TelemetryAndLog, "Tele_Log",    6144, NULL, 1, NULL, 0);

    xTaskCreatePinnedToCore(BenchTask_FlightControl,   "FC_500Hz",    8192, NULL, 5, &hTaskFc,  1);
    xTaskCreatePinnedToCore(BenchTask_ReadIMU,         "IMU_1000Hz",  4096, NULL, 6, &hTaskImu, 1);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
