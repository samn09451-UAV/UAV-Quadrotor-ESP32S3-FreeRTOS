#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>

// Nạp file cấu hình chung của dự án
#include "../src/config/Config.h"

// Nạp các driver cảm biến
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

// Đối tượng ESEKF_Attitude
ESEKF_Params params;
ESEKF_Attitude esekf(params);

// Thời gian chu kỳ
uint32_t lastLoopTime = 0;
uint32_t lastPrintTime = 0;

// Các biến đếm & theo dõi tần số fuse thực tế của La bàn
uint32_t magFuseCount = 0;
uint32_t lastMagRateCheckTime = 0;
float currentMagFuseRateHz = 0.0f;

// =============================================================================
// ENUM CHẾ ĐỘ TEST RIÊNG BIỆT (5 BÀI TEST CHUYÊN BIỆT)
// =============================================================================
enum TestMode {
    TEST_MODE_MENU = 0,
    TEST_ACCEL_GATES = 1,       // Bài test 1: Accel Hard Gate & Soft Adaptive Noise
    TEST_INNOVATION_GATE = 2,    // Bài test 2: Chi-squared Innovation Gate (Chống nhiễu sốc)
    TEST_MAG_HARD_IRON = 3,      // Bài test 3: Tự động học & Kẹp Mag Hard-Iron Bias
    TEST_SPIN_RATE_LIMITER = 4,  // Bài test 4: Spin Gate (>30 dps) & Rate Limiter (10Hz)
    TEST_NIS_TUNING = 5          // Bài test 5: Đo NIS (y^2/S) chuẩn hóa vector (mục tiêu 0.60 - 0.67)
};

TestMode currentTestMode = TEST_ACCEL_GATES; // Mặc định vào bài test 1

// =============================================================================
// HIỂN THỊ HƯỚNG DẪN TỪNG BÀI TEST
// =============================================================================
void printMainMenu() {
    Serial.println("\n==========================================================================");
    Serial.println("     BO TEST CHUYEN BIET TUNG THONG SO MOI CUA ESEKF 9-STATE");
    Serial.println("==========================================================================");
    Serial.println("  [1] TEST ACCEL HARD GATE & ADAPTIVE NOISE (accelGateLow/High, accelAdaptGain)");
    Serial.println("  [2] TEST CHI-SQUARED INNOVATION GATE (innovationGate = 25.0 ~ 5-sigma)");
    Serial.println("  [3] TEST TU DONG HOC & KEP HARD-IRON BIAS (magBiasWalk, magBiasLimit)");
    Serial.println("  [4] TEST SPIN GATE & RATE LIMITER 10HZ (spinThreshold, settleDelay, magFuseMinDt)");
    Serial.println("  [5] TEST CHI SO NIS TRUCTIEP (meanNis, rejectRatio)");
    Serial.println("--------------------------------------------------------------------------");
    Serial.println("  LENH CHINH THONG SO TRUC TIEP:");
    Serial.println("    gatelow <val>   : Dat nguong gate duoi (VD: gatelow 0.7)");
    Serial.println("    gatehigh <val>  : Dat nguong gate tren (VD: gatehigh 1.3)");
    Serial.println("    adapt <val>     : Dat he so soft adaptive (VD: adapt 80.0)");
    Serial.println("    chi2 <val>      : Dat nguong Chi-squared (VD: chi2 16.0 ~ 4-sigma)");
    Serial.println("    spin <val>      : Dat nguong Spin Gate deg/s (VD: spin 25.0)");
    Serial.println("    settle <val>    : Dat do tre lang la ban ms (VD: settle 400)");
    Serial.println("    maglimit <val>  : Dat gioi han kep bias la ban (VD: maglimit 0.4)");
    Serial.println("    qa <val> / qm <val> / qg <val> : Chinh R_accel, R_mag, Q_gyro");
    Serial.println("    menu            : Quay lai in Menu nay");
    Serial.println("==========================================================================\n");
}

void switchMode(TestMode mode) {
    currentTestMode = mode;
    esekf.resetDiagnostics();
    Serial.println("\n--------------------------------------------------------------------------");
    switch (mode) {
        case TEST_ACCEL_GATES:
            Serial.println("[BAT CHE DO 1: TEST ACCEL HARD GATE & ADAPTIVE NOISE]");
            Serial.println("-> HUONG DAN: ");
            Serial.println("   1. Go manh vao drone hoac lac manh -> ||a|| vuot [0.6, 1.4]g -> GATE KHOA (REJECT)");
            Serial.println("   2. Khi nghieng tang toc nhanh -> R_adapt tu dong no to de chong keo lech goc.");
            break;
        case TEST_INNOVATION_GATE:
            Serial.println("[BAT CHE DO 2: TEST CHI-SQUARED INNOVATION GATE (5-SIGMA)]");
            Serial.println("-> HUONG DAN: ");
            Serial.println("   Dua mot mieng nam cham hoac kim loai lai gan la ban dot ngot.");
            Serial.println("   Quan sat Chi2_NIS vuot 25.0 -> INNOVATION GATE KHOA, bao ve Yaw khong bi quay giat!");
            break;
        case TEST_MAG_HARD_IRON:
            Serial.println("[BAT CHE DO 3: TEST TU DONG HOC & KEP HARD-IRON BIAS]");
            Serial.println("-> HUONG DAN: ");
            Serial.println("   Xoay nhe drone theo cac huong khac nhau.");
            Serial.println("   Quan sat 3 gia tri MagBiasX, MagBiasY, MagBiasZ tu dong hoi tu va khong bao gio vuot qua MagLimit.");
            break;
        case TEST_SPIN_RATE_LIMITER:
            Serial.println("[BAT CHE DO 4: TEST SPIN GATE (>30 dps) & RATE LIMITER 10HZ]");
            Serial.println("-> HUONG DAN: ");
            Serial.println("   1. Xoay tron drone bang tay nhanh (> 30 deg/s) -> SPIN GATE KHOA la ban ngay lap tuc.");
            Serial.println("   2. Dung xoay -> Settle Delay dem 300ms de tu truong lang xuong moi mo lai.");
            Serial.println("   3. Quan sat tan so fuse thuc te cua la ban on dinh tai ~10Hz (100ms/lan).");
            break;
        case TEST_NIS_TUNING:
            Serial.println("[BAT CHE DO 5: TEST CHI SO NIS CHUAN HOA]");
            Serial.println("-> HUONG DAN: ");
            Serial.println("   De drone nam yen. Chinh 'qa <val>' de Accel_meanNIS nam trong khoang 0.60 - 0.67.");
            break;
        default:
            break;
    }
    Serial.println("--------------------------------------------------------------------------\n");
}

void handleSerialCommands() {
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() == 0) return;

        ESEKF_Params p = esekf.getParams();

        if (input.equals("1")) switchMode(TEST_ACCEL_GATES);
        else if (input.equals("2")) switchMode(TEST_INNOVATION_GATE);
        else if (input.equals("3")) switchMode(TEST_MAG_HARD_IRON);
        else if (input.equals("4")) switchMode(TEST_SPIN_RATE_LIMITER);
        else if (input.equals("5")) switchMode(TEST_NIS_TUNING);
        else if (input.equalsIgnoreCase("menu")) printMainMenu();
        else if (input.startsWith("gatelow ")) {
            p.accelGateLow_g = input.substring(8).toFloat();
            esekf.setParams(p);
            Serial.printf("[OK] Dat accelGateLow_g = %.2fg\n", p.accelGateLow_g);
        } else if (input.startsWith("gatehigh ")) {
            p.accelGateHigh_g = input.substring(9).toFloat();
            esekf.setParams(p);
            Serial.printf("[OK] Dat accelGateHigh_g = %.2fg\n", p.accelGateHigh_g);
        } else if (input.startsWith("adapt ")) {
            p.accelAdaptGain = input.substring(6).toFloat();
            esekf.setParams(p);
            Serial.printf("[OK] Dat accelAdaptGain = %.1f\n", p.accelAdaptGain);
        } else if (input.startsWith("chi2 ")) {
            p.innovationGate = input.substring(5).toFloat();
            esekf.setParams(p);
            Serial.printf("[OK] Dat innovationGate = %.1f (%.1f-sigma)\n", p.innovationGate, sqrtf(p.innovationGate));
        } else if (input.startsWith("spin ")) {
            p.spinThreshold_dps = input.substring(5).toFloat();
            esekf.setParams(p);
            Serial.printf("[OK] Dat spinThreshold_dps = %.1f deg/s\n", p.spinThreshold_dps);
        } else if (input.startsWith("settle ")) {
            p.settleDelay_ms = input.substring(7).toInt();
            esekf.setParams(p);
            Serial.printf("[OK] Dat settleDelay_ms = %u ms\n", p.settleDelay_ms);
        } else if (input.startsWith("maglimit ")) {
            p.magBiasLimit_norm = input.substring(9).toFloat();
            esekf.setParams(p);
            Serial.printf("[OK] Dat magBiasLimit_norm = %.2f\n", p.magBiasLimit_norm);
        } else if (input.startsWith("qa ")) {
            p.accelNoise_g = input.substring(3).toFloat();
            esekf.setParams(p);
            esekf.resetDiagnostics();
            Serial.printf("[OK] Dat accelNoise_g = %.4fg\n", p.accelNoise_g);
        } else if (input.startsWith("qm ")) {
            p.magNoise_norm = input.substring(3).toFloat();
            esekf.setParams(p);
            esekf.resetDiagnostics();
            Serial.printf("[OK] Dat magNoise_norm = %.4f\n", p.magNoise_norm);
        } else if (input.startsWith("qg ")) {
            p.gyroNoiseArw_degPerSqrtS = input.substring(3).toFloat();
            esekf.setParams(p);
            Serial.printf("[OK] Dat gyroNoiseArw = %.4f deg/sqrt(s)\n", p.gyroNoiseArw_degPerSqrtS);
        } else if (input.equalsIgnoreCase("r")) {
            ICM20602_Data d = imu.readAll();
            QMC5883P_Data m = compass.readCalibrated();
            esekf.initAttitude(d.accelX, d.accelY, d.accelZ, m.x, m.y, m.z, MAG_DECLINATION_DEG);
            Serial.println("[RESET] Da reset bo loc ve vi the ban dau!");
        } else {
            printMainMenu();
        }
    }
}

// =============================================================================
// SETUP
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    // Khởi tạo SPI cho IMU
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    delay(100);
    if (!imu.begin()) {
        Serial.println("[ERROR] Khong tim thay IMU ICM-20602 qua SPI!");
        while (1) delay(100);
    }

    // Khởi tạo I2C cho La bàn
    if (!compass.begin(I2C_SDA_PIN, I2C_SCL_PIN)) {
        Serial.println("[ERROR] Khong tim thay La ban QMC5883P qua I2C!");
        while (1) delay(100);
    }

    // Nạp calibration từ NVS Flash
    prefs.begin("calib", true);
    imu.setAccelBias(prefs.getFloat("ax", 0.0f), prefs.getFloat("ay", 0.0f), prefs.getFloat("az", 0.0f));
    compass.setCalibration(prefs.getFloat("mx_off", 0.0f), prefs.getFloat("my_off", 0.0f), prefs.getFloat("mz_off", 0.0f),
                           prefs.getFloat("mx_scl", 1.0f), prefs.getFloat("my_scl", 1.0f), prefs.getFloat("mz_scl", 1.0f));
    prefs.end();

    // Căn chỉnh góc ban đầu (Cold-start Alignment)
    delay(500);
    ICM20602_Data imuInit = imu.readAll();
    QMC5883P_Data magInit = compass.readCalibrated();
    esekf.initAttitude(imuInit.accelX, imuInit.accelY, imuInit.accelZ,
                       magInit.x, magInit.y, magInit.z, MAG_DECLINATION_DEG);

    printMainMenu();
    switchMode(TEST_ACCEL_GATES);

    lastLoopTime = micros();
    lastMagRateCheckTime = millis();
}

// =============================================================================
// LOOP CHÍNH (500Hz)
// =============================================================================
void loop() {
    // 1. Nhận lệnh Serial
    handleSerialCommands();

    // 2. Tính dt chu kỳ
    uint32_t now = micros();
    float dt = (now - lastLoopTime) / 1000000.0f;
    lastLoopTime = now;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.002f;

    // 3. Đọc cảm biến
    ICM20602_Data imuData = imu.readAll();
    QMC5883P_Data magData = compass.readCalibrated();

    // 4. Bước 1: Predict (500Hz)
    esekf.predict(imuData.gyroX * QM_DEG2RAD,
                  imuData.gyroY * QM_DEG2RAD,
                  imuData.gyroZ * QM_DEG2RAD, dt);

    // 5. Bước 2: Update Accel (500Hz)
    bool accelFused = esekf.updateAccel(imuData.accelX, imuData.accelY, imuData.accelZ);

    // 6. Bước 3: Update Mag (fuse theo magFuseMinDt_ms)
    bool magFused = esekf.updateMag(magData.x, magData.y, magData.z, imuData.gyroZ, millis());
    if (magFused) magFuseCount++;

    // Đo tần số fuse la bàn thực tế mỗi 1 giây
    if (millis() - lastMagRateCheckTime >= 1000) {
        currentMagFuseRateHz = (float)magFuseCount * 1000.0f / (float)(millis() - lastMagRateCheckTime);
        magFuseCount = 0;
        lastMagRateCheckTime = millis();
    }

    // 7. Lấy góc và trạng thái
    float roll, pitch, yaw;
    esekf.getEulerDeg(roll, pitch, yaw);

    float bmx, bmy, bmz;
    esekf.getMagBias(bmx, bmy, bmz);

    const ESEKF_Params& p = esekf.getParams();
    const ESEKF_Diagnostics& diag = esekf.getDiagnostics();

    // Độ lớn vector gia tốc thực tế
    float accelNorm = sqrtf(imuData.accelX*imuData.accelX + imuData.accelY*imuData.accelY + imuData.accelZ*imuData.accelZ);
    float dev1g = fabsf(accelNorm - 1.0f);
    float r_adapt = (p.accelNoise_g * p.accelNoise_g) * (1.0f + p.accelAdaptGain * dev1g * dev1g);

    // 8. In kết quả theo chế độ bài test (khoảng 10Hz = mỗi 100ms)
    if (millis() - lastPrintTime >= 100) {
        lastPrintTime = millis();

        switch (currentTestMode) {
            case TEST_ACCEL_GATES: {
                bool isGatePassed = (accelNorm >= p.accelGateLow_g && accelNorm <= p.accelGateHigh_g);
                Serial.printf("[ACCEL GATE] ||a||:%5.2fg | Gate:[%.2f-%.2f]g -> %s | R_adapt:%7.4f (x%4.1f) | Roll:%5.1f P:%5.1f\n",
                              accelNorm,
                              p.accelGateLow_g, p.accelGateHigh_g,
                              isGatePassed ? "PASSED " : "REJECTED (KHOA)",
                              r_adapt,
                              r_adapt / (p.accelNoise_g * p.accelNoise_g),
                              roll, pitch);
                break;
            }

            case TEST_INNOVATION_GATE: {
                float nis = diag.mag.lastNis;
                bool isChi2Passed = (nis <= p.innovationGate);
                Serial.printf("[CHI-2 GATE] Mag_NIS:%6.2f | Nguong Gate:%.1f (5-sigma) -> %s | MagRejects:%u | Yaw:%5.1f\n",
                              nis,
                              p.innovationGate,
                              isChi2Passed ? "PASS (FUSE OK)" : "REJECTED (DI THUONG!)",
                              diag.mag.rejected,
                              yaw);
                break;
            }

            case TEST_MAG_HARD_IRON: {
                Serial.printf("[HARD-IRON] BiasX:%+6.3f | BiasY:%+6.3f | BiasZ:%+6.3f | Limit:±%.2f | Yaw:%5.1f\n",
                              bmx, bmy, bmz,
                              p.magBiasLimit_norm,
                              yaw);
                break;
            }

            case TEST_SPIN_RATE_LIMITER: {
                bool isSpinning = (fabsf(imuData.gyroZ) > p.spinThreshold_dps);
                Serial.printf("[SPIN GATE] GyroZ:%+6.1fdps | Nguong:%.1f -> %s | FuseRate:%4.1fHz (Muc tieu 10Hz) | Blocked:%u lan\n",
                              imuData.gyroZ,
                              p.spinThreshold_dps,
                              isSpinning ? "SPINNING (KHOA LA BAN!)" : (esekf.isMagActive() ? "ACTIVE (DANG FUSE)" : "SETTLING..."),
                              currentMagFuseRateHz,
                              diag.magBlockedBySpinGate);
                break;
            }

            case TEST_NIS_TUNING: {
                Serial.printf("[NIS TUNING] a_meanNIS:%4.2f (Muc tieu 0.60-0.67) | a_Rej:%4.1f%% || m_meanNIS:%4.2f | m_Rej:%4.1f%%\n",
                              diag.accel.meanNis, 100.0f * diag.accel.rejectRatio(),
                              diag.mag.meanNis,   100.0f * diag.mag.rejectRatio());
                break;
            }

            default:
                break;
        }
    }

    delayMicroseconds(500); // 500Hz loop
}
