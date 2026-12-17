#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>

// Nạp file cấu hình chung của dự án
#include "../src/config/Config.h"

// Nạp các driver cảm biến trực tiếp
#include "../src/sensors/ICM20602.h"
#include "../src/sensors/ICM20602.cpp"
#include "../src/sensors/QMC5883P.h"
#include "../src/sensors/QMC5883P.cpp"

// Nạp thuật toán ESEKF 9-state & QuatMath mới
#include "../src/estimation/QuatMath.h"
#include "../src/estimation/ESEKF_Attitude.h"
#include "../src/estimation/ESEKF_Attitude.cpp"

// Khởi tạo phần cứng
ICM20602 imu(ICM_CS_PIN);
QMC5883P compass;
Preferences prefs;

// =============================================================================
// KHỞI TẠO BỘ LỌC VỚI ESEKF_Params
// =============================================================================
ESEKF_Params tuneParams;
ESEKF_Attitude esekf(tuneParams);

// Thời gian chu kỳ
uint32_t lastLoopTime = 0;
uint32_t lastPrintTime = 0;
uint32_t lastNisLogTime = 0;

// Chế độ hiển thị: true = Serial Plotter (đồ thị), false = Bảng văn bản (Text)
bool isPlotterMode = true;

// =============================================================================
// CÁC HÀM TIỆN ÍCH & CALIBRATION
// =============================================================================
void printHelp() {
    Serial.println("\n========================================================");
    Serial.println("   LENH DIEU KHIEN TUNING Q & R CHO ESEKF 9-STATE (NIS)");
    Serial.println("========================================================");
    Serial.println("  qa <val>   : Dat R_accel sigma (g)        [VD: qa 0.08] -> Muc tieu NIS ~ 0.60 - 0.67");
    Serial.println("  qm <val>   : Dat R_mag sigma (norm)       [VD: qm 0.05]");
    Serial.println("  qg <val>   : Dat Q_gyro ARW (deg/sqrt(s)) [VD: qg 0.50] -> Chinh qua test dong");
    Serial.println("  qbg <val>  : Dat Q_bias_g walk            [VD: qbg 0.003]");
    Serial.println("  qbm <val>  : Dat Q_bias_m walk            [VD: qbm 0.001]");
    Serial.println("  gate <val> : Dat Chi-squared Gate         [VD: gate 25.0] (5-sigma)");
    Serial.println("  p          : Xem bang thong so Params & NIS hien tai");
    Serial.println("  resetnis   : Xoa bo dem NIS de do lai tu dau");
    Serial.println("  mode       : Chuyen doi che do (Plotter <-> Text)");
    Serial.println("  profile    : Tu dong do do lech chuan thuc te (3 giay)");
    Serial.println("  r          : Reset bo loc ve phang");
    Serial.println("  c          : Calib Gyro + Accel tinh (de yen drone)");
    Serial.println("  m          : Calib La ban QMC5883P (xoay 3 truc 30s)");
    Serial.println("========================================================\n");
}

void printCurrentParams() {
    const ESEKF_Params& p = esekf.getParams();
    const ESEKF_Diagnostics& d = esekf.getDiagnostics();

    Serial.println("\n----------------- BANG THONG SO ESEKF PARAMS -----------------");
    Serial.printf("  [NHOM A: NHIEU]\n");
    Serial.printf("    R_accel  (sigma): %.4f g           | NIS mean: %.2f (Muc tieu: 0.60-0.67) | Reject: %.1f%%\n",
                  p.accelNoise_g, d.accel.meanNis, 100.0f * d.accel.rejectRatio());
    Serial.printf("    R_mag    (sigma): %.4f norm        | NIS mean: %.2f                       | Reject: %.1f%%\n",
                  p.magNoise_norm, d.mag.meanNis, 100.0f * d.mag.rejectRatio());
    Serial.printf("    Q_gyro   (ARW)  : %.4f deg/sqrt(s)\n", p.gyroNoiseArw_degPerSqrtS);
    Serial.printf("    Q_bias_g (walk) : %.5f dps/sqrt(s)\n", p.gyroBiasWalk_dpsPerSqrtS);
    Serial.printf("    Q_bias_m (walk) : %.5f norm/sqrt(s)\n", p.magBiasWalk_normPerSqrtS);
    Serial.printf("  [NHOM C: GATE & NGUONG]\n");
    Serial.printf("    Innov Gate (Chi^2): %.1f (%.1f-sigma)\n", p.innovationGate, sqrtf(p.innovationGate));
    Serial.printf("    Accel Gate Hard   : [%.2fg, %.2fg] | Hard Rejects: %u\n", p.accelGateLow_g, p.accelGateHigh_g, d.accelHardGateRejects);
    Serial.printf("    Spin Gate Blocked : %u lan | Mag Status: %s\n", d.magBlockedBySpinGate, esekf.isMagActive() ? "ACTIVE" : "LOCKED/WAITING");
    Serial.println("--------------------------------------------------------------\n");
}

// Hàm tự động đo độ lệch chuẩn (Standard Deviation) thực tế khi để yên drone
void runAutoNoiseProfiler() {
    Serial.println("\n[PROFILER] DANG DO NHIEU THUC TE TRONG 3 GIAY (DE YEN DRONE)...");
    const int SAMPLES = 600; // 600 mau trong 3 giay (200Hz)
    float gx_arr[SAMPLES], gy_arr[SAMPLES], gz_arr[SAMPLES];
    float ax_arr[SAMPLES], ay_arr[SAMPLES], az_arr[SAMPLES];

    for (int i = 0; i < SAMPLES; i++) {
        ICM20602_Data d = imu.readAll();
        gx_arr[i] = d.gyroX;  gy_arr[i] = d.gyroY;  gz_arr[i] = d.gyroZ;
        ax_arr[i] = d.accelX; ay_arr[i] = d.accelY; az_arr[i] = d.accelZ;
        delay(5);
    }

    // Tinh trung binh
    float mean_gx=0, mean_gy=0, mean_gz=0;
    float mean_ax=0, mean_ay=0, mean_az=0;
    for (int i = 0; i < SAMPLES; i++) {
        mean_gx += gx_arr[i]; mean_gy += gy_arr[i]; mean_gz += gz_arr[i];
        mean_ax += ax_arr[i]; mean_ay += ay_arr[i]; mean_az += az_arr[i];
    }
    mean_gx /= SAMPLES; mean_gy /= SAMPLES; mean_gz /= SAMPLES;
    mean_ax /= SAMPLES; mean_ay /= SAMPLES; mean_az /= SAMPLES;

    // Tinh phuong sai va do lech chuan (sigma)
    float var_gx=0, var_gy=0, var_gz=0;
    float var_ax=0, var_ay=0, var_az=0;
    for (int i = 0; i < SAMPLES; i++) {
        var_gx += (gx_arr[i] - mean_gx) * (gx_arr[i] - mean_gx);
        var_gy += (gy_arr[i] - mean_gy) * (gy_arr[i] - mean_gy);
        var_gz += (gz_arr[i] - mean_gz) * (gz_arr[i] - mean_gz);
        var_ax += (ax_arr[i] - mean_ax) * (ax_arr[i] - mean_ax);
        var_ay += (ay_arr[i] - mean_ay) * (ay_arr[i] - mean_ay);
        var_az += (az_arr[i] - mean_az) * (az_arr[i] - mean_az);
    }
    float sigma_g = sqrtf((var_gx + var_gy + var_gz) / (3.0f * (SAMPLES - 1)));
    float sigma_a = sqrtf((var_ax + var_ay + var_az) / (3.0f * (SAMPLES - 1)));

    Serial.println("\n================ KET QUA PHAN TICH NHIEU ================");
    Serial.printf("  Gyro Noise  (Sigma thuc te): %.4f deg/s\n", sigma_g);
    Serial.printf("  Accel Noise (Sigma thuc te): %.4f g\n", sigma_a);
    Serial.println("  -> DE XUAT AP DUNG CHO ESEKF_Params:");
    Serial.printf("     tuneParams.accelNoise_g = %.4f (hoac x1.5 neu bay rung dong)\n", sigma_a);
    Serial.printf("     tuneParams.gyroNoiseArw_degPerSqrtS = %.4f\n", sigma_g);
    Serial.println("=========================================================\n");
}

void runGyroAccelCalib() {
    Serial.println("\n[CALIB] Bat dau calib Gyro (De yen drone, khong cham)...");
    imu.calibrateGyro(2000);
    Serial.println("[CALIB] Bat dau calib Accel (De drone nam ngang phang)...");
    delay(1000);
    imu.calibrateAccel(2000);

    float bx, by, bz;
    imu.getAccelBias(bx, by, bz);
    prefs.begin("calib", false);
    prefs.putFloat("ax", bx);
    prefs.putFloat("ay", by);
    prefs.putFloat("az", bz);
    prefs.end();
    Serial.println("[CALIB] Hoan tat calib Gyro & Accel va da luu vao NVS!");
}

void runCompassCalib() {
    Serial.println("\n[MAG CALIB] BAT DAU CALIB LA BAN. HAY XOAY DRONE XUNG QUANH CA 3 TRUC TRONG 30S...");
    delay(2000);

    int16_t minX = 32767, maxX = -32768;
    int16_t minY = 32767, maxY = -32768;
    int16_t minZ = 32767, maxZ = -32768;

    uint32_t start = millis();
    uint32_t lastPrint = 0;

    while (millis() - start < 30000) {
        QMC5883P_RawData raw = compass.readRaw();
        if (raw.x < minX) minX = raw.x; if (raw.x > maxX) maxX = raw.x;
        if (raw.y < minY) minY = raw.y; if (raw.y > maxY) maxY = raw.y;
        if (raw.z < minZ) minZ = raw.z; if (raw.z > maxZ) maxZ = raw.z;

        if (millis() - lastPrint > 1000) {
            lastPrint = millis();
            int left = 30 - (millis() - start) / 1000;
            Serial.printf("[MAG CALIB] Con lai %ds... Min/Max: X[%d,%d] Y[%d,%d] Z[%d,%d]\n", left, minX, maxX, minY, maxY, minZ, maxZ);
        }
        delay(20);
    }

    float offX = (maxX + minX) / 2.0f;
    float offY = (maxY + minY) / 2.0f;
    float offZ = (maxZ + minZ) / 2.0f;

    float deltaX = (maxX - minX) / 2.0f;
    float deltaY = (maxY - minY) / 2.0f;
    float deltaZ = (maxZ - minZ) / 2.0f;
    float avgDelta = (deltaX + deltaY + deltaZ) / 3.0f;

    float sclX = avgDelta / deltaX;
    float sclY = avgDelta / deltaY;
    float sclZ = avgDelta / deltaZ;

    compass.setCalibration(offX, offY, offZ, sclX, sclY, sclZ);

    prefs.begin("calib", false);
    prefs.putFloat("mx_off", offX); prefs.putFloat("my_off", offY); prefs.putFloat("mz_off", offZ);
    prefs.putFloat("mx_scl", sclX); prefs.putFloat("my_scl", sclY); prefs.putFloat("mz_scl", sclZ);
    prefs.end();

    Serial.println("[MAG CALIB] Hoan tat va da luu thong so vao NVS Flash!");
}

void handleSerialCommands() {
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() == 0) return;

        ESEKF_Params p = esekf.getParams();

        if (input.equalsIgnoreCase("p")) {
            printCurrentParams();
        } else if (input.equalsIgnoreCase("resetnis")) {
            esekf.resetDiagnostics();
            Serial.println("[OK] Da reset bo dem va NIS ve 0 de do lai!");
        } else if (input.equalsIgnoreCase("mode")) {
            isPlotterMode = !isPlotterMode;
            Serial.printf("[MODE] Da chuyen sang: %s\n", isPlotterMode ? "Serial Plotter (Graph)" : "Text Monitor");
        } else if (input.equalsIgnoreCase("profile")) {
            runAutoNoiseProfiler();
        } else if (input.equalsIgnoreCase("r")) {
            ICM20602_Data d = imu.readAll();
            QMC5883P_Data m = compass.readCalibrated();
            esekf.initAttitude(d.accelX, d.accelY, d.accelZ, m.x, m.y, m.z, MAG_DECLINATION_DEG);
            Serial.println("[RESET] Da reset bo loc ESEKF ve can chinh ban dau!");
        } else if (input.equalsIgnoreCase("c")) {
            runGyroAccelCalib();
        } else if (input.equalsIgnoreCase("m")) {
            runCompassCalib();
        } else if (input.startsWith("qa ") || input.startsWith("QA ")) {
            p.accelNoise_g = input.substring(3).toFloat();
            esekf.setParams(p);
            esekf.resetDiagnostics();
            printCurrentParams();
        } else if (input.startsWith("qm ") || input.startsWith("QM ")) {
            p.magNoise_norm = input.substring(3).toFloat();
            esekf.setParams(p);
            esekf.resetDiagnostics();
            printCurrentParams();
        } else if (input.startsWith("qg ") || input.startsWith("QG ")) {
            p.gyroNoiseArw_degPerSqrtS = input.substring(3).toFloat();
            esekf.setParams(p);
            printCurrentParams();
        } else if (input.startsWith("qbg ") || input.startsWith("QBG ")) {
            p.gyroBiasWalk_dpsPerSqrtS = input.substring(4).toFloat();
            esekf.setParams(p);
            printCurrentParams();
        } else if (input.startsWith("qbm ") || input.startsWith("QBM ")) {
            p.magBiasWalk_normPerSqrtS = input.substring(4).toFloat();
            esekf.setParams(p);
            printCurrentParams();
        } else if (input.startsWith("gate ") || input.startsWith("GATE ")) {
            p.innovationGate = input.substring(5).toFloat();
            esekf.setParams(p);
            esekf.resetDiagnostics();
            printCurrentParams();
        } else {
            printHelp();
        }
    }
}

// =============================================================================
// SETUP
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n========================================================");
    Serial.println("  CHUONG TRINH TEST & TUNING ESEKF 9-STATE (VOI NIS)");
    Serial.println("========================================================");

    // 1. Khoi tao SPI cho IMU
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    delay(100);
    if (!imu.begin()) {
        Serial.println("[ERROR] Khong tim thay IMU ICM-20602 qua SPI!");
        while (1) { delay(100); }
    }
    Serial.println("[OK] Khoi tao IMU ICM-20602 thanh cong.");

    // 2. Khoi tao I2C cho La ban QMC5883P
    if (!compass.begin(I2C_SDA_PIN, I2C_SCL_PIN)) {
        Serial.println("[ERROR] Khong tim thay La ban QMC5883P qua I2C!");
        while (1) { delay(100); }
    }
    Serial.println("[OK] Khoi tao La ban QMC5883P thanh cong.");

    // 3. Load calibration tu NVS
    prefs.begin("calib", true);
    float ax = prefs.getFloat("ax", 0.0f);
    float ay = prefs.getFloat("ay", 0.0f);
    float az = prefs.getFloat("az", 0.0f);
    imu.setAccelBias(ax, ay, az);

    float mx_off = prefs.getFloat("mx_off", 0.0f);
    float my_off = prefs.getFloat("my_off", 0.0f);
    float mz_off = prefs.getFloat("mz_off", 0.0f);
    float mx_scl = prefs.getFloat("mx_scl", 1.0f);
    float my_scl = prefs.getFloat("my_scl", 1.0f);
    float mz_scl = prefs.getFloat("mz_scl", 1.0f);
    compass.setCalibration(mx_off, my_off, mz_off, mx_scl, my_scl, mz_scl);
    prefs.end();
    Serial.println("[OK] Da nạp thong so hieu chuan tu NVS Flash.");

    // 4. Căn chỉnh góc ban đầu cho ESEKF (Cold-start Alignment)
    delay(500);
    ICM20602_Data imuInit = imu.readAll();
    QMC5883P_Data magInit = compass.readCalibrated();
    esekf.initAttitude(imuInit.accelX, imuInit.accelY, imuInit.accelZ,
                       magInit.x, magInit.y, magInit.z, MAG_DECLINATION_DEG);
    Serial.println("[OK] Bo loc ESEKF 9-state da can chinh xong vi the ban dau!");

    printHelp();
    printCurrentParams();

    lastLoopTime = micros();
}

// =============================================================================
// LOOP CHÍNH (CHẠY 500Hz)
// =============================================================================
void loop() {
    // 1. Xử lý lệnh cấu hình qua Serial
    handleSerialCommands();

    // 2. Tính dt chu kỳ
    uint32_t now = micros();
    float dt = (now - lastLoopTime) / 1000000.0f;
    lastLoopTime = now;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.002f; // Bảo vệ dt

    // 3. Đọc cảm biến
    ICM20602_Data imuData = imu.readAll();
    QMC5883P_Data magData = compass.readCalibrated();

    // 4. BƯỚC 1: PREDICT (500Hz) — Đổi Deg/s sang Rad/s
    esekf.predict(imuData.gyroX * QM_DEG2RAD,
                  imuData.gyroY * QM_DEG2RAD,
                  imuData.gyroZ * QM_DEG2RAD, dt);

    // 5. BƯỚC 2: UPDATE ACCEL (500Hz)
    esekf.updateAccel(imuData.accelX, imuData.accelY, imuData.accelZ);

    // 6. BƯỚC 3: UPDATE MAG (Bộ lọc tự điều tiết fuse theo params.magFuseMinDt_ms)
    esekf.updateMag(magData.x, magData.y, magData.z, imuData.gyroZ, millis());

    // 7. Lấy góc đầu ra
    float roll, pitch, yaw;
    esekf.getEulerDeg(roll, pitch, yaw);

    float bgx, bgy, bgz;
    esekf.getGyroBias(bgx, bgy, bgz);

    const ESEKF_Diagnostics& diag = esekf.getDiagnostics();

    // 8. Xuất dữ liệu ra Serial (50Hz = mỗi 20ms cho đồ thị, hoặc 10Hz cho NIS log)
    if (millis() - lastPrintTime >= 20) {
        lastPrintTime = millis();

        if (isPlotterMode) {
            // Định dạng Serial Plotter: các biến cách nhau bởi dấu cách
            // Cung cấp cả NIS để vẽ đồ thị theo dõi độ ổn định
            Serial.printf("Roll:%.2f Pitch:%.2f Yaw:%.2f AccelNIS:%.2f MagNIS:%.2f TargetNIS:0.63 GyroBiasZ:%.3f MagActive:%d\n",
                          roll, pitch, yaw,
                          diag.accel.meanNis, diag.mag.meanNis,
                          bgz * QM_RAD2DEG,
                          esekf.isMagActive() ? 10 : 0);
        } else {
            // Định dạng Bảng văn bản (xuất 10Hz = mỗi 100ms)
            if (millis() - lastNisLogTime >= 100) {
                lastNisLogTime = millis();
                Serial.printf("[ESEKF] R:%6.2f | P:%6.2f | Y:%6.2f || aNIS:%4.2f (Rej:%4.1f%%) | mNIS:%4.2f (Rej:%4.1f%%) || BiasZ:%5.2f dps\n",
                              roll, pitch, yaw,
                              diag.accel.meanNis, 100.0f * diag.accel.rejectRatio(),
                              diag.mag.meanNis,   100.0f * diag.mag.rejectRatio(),
                              bgz * QM_RAD2DEG);
            }
        }
    }

    // Giữ nhịp loop khoảng 500Hz (~2ms)
    delayMicroseconds(500);
}
