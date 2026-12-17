/*
  =============================================================================
  TEST BENCH ĐỘC LẬP: HIỆU CHUẨN TOÀN DIỆN (IMU + LA BÀN) & ESEKF 9 TRẠNG THÁI
  =============================================================================
  Mục đích:
    - Kiểm thử riêng lẻ toàn bộ thuật toán ước lượng thái độ ESEKF và La bàn
    - TÍCH HỢP ĐẦY ĐỦ BỘ 3 HIỆU CHUẨN:
        1. Calib Gyroscope (Con quay hồi chuyển - Triệt tiêu trôi điểm 0)
        2. Calib Accelerometer (Gia tốc kế - Cân bằng phẳng Level 1g)
        3. Calib Magnetometer (La bàn - Sphere Fit mặt cầu 3D trong 30 giây)
    - Tự động lưu và đọc dữ liệu calib từ bộ nhớ Flash NVS của ESP32-S3
    - Hoàn toàn độc lập, KHÔNG ảnh hưởng đến hệ thống bay chính FC_esp32_s3
    - KHÔNG dùng động cơ, KHÔNG dùng ESC, KHÔNG cần tay cầm RC (An toàn 100%)

  Phần cứng kết nối:
    - IMU ICM20602: SPI (CS=15, MOSI=17, MISO=18, SCK=16)
    - La bàn QMC5883P: I2C (SDA=21, SCL=36, Addr=0x2C)
  =============================================================================
*/

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>

// Nhúng trực tiếp file .cpp để Arduino IDE tự động biên dịch trọn gói
#include "../src/sensors/ICM20602.cpp"
#include "../src/sensors/QMC5883P.cpp"
#include "../src/estimation/ESEKF_Attitude.cpp"
#include "../src/config/Config.h"

// Đối tượng phần cứng & bộ nhớ Flash
ICM20602 imu(ICM_CS_PIN);
QMC5883P compass;
Preferences prefs;

// Bộ lọc ESEKF 9 trạng thái
ESEKF_Attitude ekf(0.5f, 0.08f, 0.003f, 0.001f, 0.05f);
bool ekfInitialized = false;

// Chế độ in dữ liệu:
//   1: Serial Plotter mode (Roll, Pitch, Yaw, NIS_Accel, NIS_Mag)
//   2: Web Dashboard mode ($EKF,...)
//   3: Text Debug chi tiết
int outputMode = 1;

uint32_t lastLoopTime_us = 0;
uint32_t lastPrintTime_ms = 0;

// =============================================================================
// PHẦN 1: HIỆU CHUẨN GYROSCOPE (CON QUAY HỒI CHUYỂN)
// =============================================================================
void runGyroCalibration() {
    Serial.println("\n-------------------------------------------------------");
    Serial.println("  BAT DAU CALIB GYROSCOPE (DUNG CHAM VAO DRONE 2 GIAY!)");
    Serial.println("-------------------------------------------------------");
    delay(1000);

    imu.calibrateGyro(1500); // Lấy 1500 mẫu lúc đứng yên tuyệt đối

    float gx, gy, gz;
    imu.getGyroBias(gx, gy, gz);

    // Lưu vào Flash NVS
    prefs.begin("calib", false);
    prefs.putFloat("gx", gx);
    prefs.putFloat("gy", gy);
    prefs.putFloat("gz", gz);
    prefs.end();

    Serial.println("[OK] Calib Gyro hoan tat & da luu Flash NVS!");
    Serial.printf("     Gyro Bias (dps): X=%.4f | Y=%.4f | Z=%.4f\n\n", gx, gy, gz);
}

void loadGyroFromFlash() {
    prefs.begin("calib", true);
    if (prefs.isKey("gx")) {
        float gx = prefs.getFloat("gx", 0.0f);
        float gy = prefs.getFloat("gy", 0.0f);
        float gz = prefs.getFloat("gz", 0.0f);
        imu.setGyroBias(gx, gy, gz);
        Serial.printf("[NVS] Load Gyro Bias: X=%.4f, Y=%.4f, Z=%.4f dps\n", gx, gy, gz);
    } else {
        Serial.println("[!] Chua co Gyro Bias trong Flash -> Tu dong calib nhanh 1s...");
        runGyroCalibration();
    }
    prefs.end();
}

// =============================================================================
// PHẦN 2: HIỆU CHUẨN ACCELEROMETER (GIA TỐC KẾ - CÂN BẰNG PHẲNG 1G)
// =============================================================================
void runAccelCalibration() {
    Serial.println("\n-------------------------------------------------------");
    Serial.println("  BAT DAU CALIB GIA TOC KE (DAT PHANG TREN BAN 3 GIAY!)");
    Serial.println("-------------------------------------------------------");
    delay(1500);

    imu.calibrateAccel(3000); // Lấy 3000 mẫu trọng lực

    float ax, ay, az;
    imu.getAccelBias(ax, ay, az);

    // Lưu vào Flash NVS
    prefs.begin("calib", false);
    prefs.putFloat("ax", ax);
    prefs.putFloat("ay", ay);
    prefs.putFloat("az", az);
    prefs.end();

    Serial.println("[OK] Calib Accel hoan tat & da luu Flash NVS!");
    Serial.printf("     Accel Bias (g): X=%.4f | Y=%.4f | Z=%.4f\n\n", ax, ay, az);
}

void loadAccelFromFlash() {
    prefs.begin("calib", true);
    if (prefs.isKey("ax")) {
        float ax = prefs.getFloat("ax", 0.0f);
        float ay = prefs.getFloat("ay", 0.0f);
        float az = prefs.getFloat("az", 0.0f);
        imu.setAccelBias(ax, ay, az);
        Serial.printf("[NVS] Load Accel Bias: X=%.4f, Y=%.4f, Z=%.4f g\n", ax, ay, az);
    } else {
        Serial.println("[!] Chua co Accel Bias trong Flash. Bam 'a' de calib.");
    }
    prefs.end();
}

// =============================================================================
// PHẦN 3: HIỆU CHUẨN LA BÀN (SPHERE FIT 30 GIÂY)
// =============================================================================
bool solveLeastSquares4x4(float mat[4][5], float result[4]) {
    for (int col = 0; col < 4; col++) {
        int maxRow = col;
        float maxVal = fabsf(mat[col][col]);
        for (int row = col + 1; row < 4; row++) {
            if (fabsf(mat[row][col]) > maxVal) {
                maxVal = fabsf(mat[row][col]);
                maxRow = row;
            }
        }
        if (maxVal < 1e-8f) return false;
        if (maxRow != col) {
            for (int k = col; k < 5; k++) {
                float tmp = mat[col][k];
                mat[col][k] = mat[maxRow][k];
                mat[maxRow][k] = tmp;
            }
        }
        for (int row = col + 1; row < 4; row++) {
            float factor = mat[row][col] / mat[col][col];
            for (int k = col; k < 5; k++) {
                mat[row][k] -= factor * mat[col][k];
            }
        }
    }
    for (int row = 3; row >= 0; row--) {
        float sum = mat[row][4];
        for (int col = row + 1; col < 4; col++) {
            sum -= mat[row][col] * result[col];
        }
        result[row] = sum / mat[row][row];
    }
    return true;
}

void runSphereFitCalibration() {
    Serial.println("\n=======================================================");
    Serial.println("  BAT DAU HIEU CHUAN LA BAN (SPHERE FIT 30 GIAY)");
    Serial.println("=======================================================");
    Serial.println(">> Hay XOAY DEU DRONE THEO CA 3 MAT PHANG:");
    Serial.println("   1. Xoay tron nam ngang (Yaw 360)");
    Serial.println("   2. Dung dung mui len troi xoay tron");
    Serial.println("   3. Nghieng canh 90 do xoay tron");
    Serial.println("-------------------------------------------------------");

    double sum_x2 = 0, sum_y2 = 0, sum_z2 = 0;
    double sum_xy = 0, sum_xz = 0, sum_yz = 0;
    double sum_x = 0,  sum_y = 0,  sum_z = 0;
    double sum_xf = 0, sum_yf = 0, sum_zf = 0, sum_f = 0;
    int N = 0;

    int16_t minX = 32767, maxX = -32768;
    int16_t minY = 32767, maxY = -32768;
    int16_t minZ = 32767, maxZ = -32768;

    uint32_t startTime = millis();
    uint32_t lastTick = 0;

    while (millis() - startTime < 30000) {
        QMC5883P_RawData raw = compass.readRaw();
        if (raw.x != 0 || raw.y != 0 || raw.z != 0) {
            float xi = (float)raw.x;
            float yi = (float)raw.y;
            float zi = (float)raw.z;
            float fi = xi*xi + yi*yi + zi*zi;

            sum_x2 += (double)(xi * xi);
            sum_y2 += (double)(yi * yi);
            sum_z2 += (double)(zi * zi);
            sum_xy += (double)(xi * yi);
            sum_xz += (double)(xi * zi);
            sum_yz += (double)(yi * zi);
            sum_x  += (double)xi;
            sum_y  += (double)yi;
            sum_z  += (double)zi;

            sum_xf += (double)(xi * fi);
            sum_yf += (double)(yi * fi);
            sum_zf += (double)(zi * fi);
            sum_f  += (double)fi;
            N++;

            if (raw.x < minX) minX = raw.x;
            if (raw.x > maxX) maxX = raw.x;
            if (raw.y < minY) minY = raw.y;
            if (raw.y > maxY) maxY = raw.y;
            if (raw.z < minZ) minZ = raw.z;
            if (raw.z > maxZ) maxZ = raw.z;
        }

        if (millis() - lastTick >= 1000) {
            lastTick = millis();
            int remaining = 30 - (int)((millis() - startTime) / 1000);
            Serial.printf("... Con lai: %2ds | Da thu thap: %4d mau\n", remaining, N);
        }
        delay(20);
    }

    if (N < 50) {
        Serial.printf("[THAT BAI] Chi co %d mau. Kiem tra ket noi I2C!\n", N);
        return;
    }

    float mat[4][5] = {
        { (float)sum_x2, (float)sum_xy, (float)sum_xz, (float)sum_x,  (float)sum_xf },
        { (float)sum_xy, (float)sum_y2, (float)sum_yz, (float)sum_y,  (float)sum_yf },
        { (float)sum_xz, (float)sum_yz, (float)sum_z2, (float)sum_z,  (float)sum_zf },
        { (float)sum_x,  (float)sum_y,  (float)sum_z,  (float)N,      (float)sum_f  }
    };

    float abcd[4];
    if (!solveLeastSquares4x4(mat, abcd)) {
        Serial.println("[THAT BAI] Ma tran suy bien! Ban chua xoay du 3 chieu.");
        return;
    }

    float offX = abcd[0] / 2.0f;
    float offY = abcd[1] / 2.0f;
    float offZ = abcd[2] / 2.0f;
    float rSq  = offX*offX + offY*offY + offZ*offZ + abcd[3];

    if (rSq <= 0.0f) {
        Serial.println("[THAT BAI] Ban kinh hinh cau bi am! Nhieu qua lon.");
        return;
    }
    float radius = sqrtf(rSq);

    float dX = (maxX - minX) / 2.0f;
    float dY = (maxY - minY) / 2.0f;
    float dZ = (maxZ - minZ) / 2.0f;
    float avgD = (dX + dY + dZ) / 3.0f;
    float sclX = avgD / dX;
    float sclY = avgD / dY;
    float sclZ = avgD / dZ;

    // Lưu vào Flash NVS
    prefs.begin("calib", false);
    prefs.putFloat("mx_off", offX);
    prefs.putFloat("my_off", offY);
    prefs.putFloat("mz_off", offZ);
    prefs.putFloat("mx_scl", sclX);
    prefs.putFloat("my_scl", sclY);
    prefs.putFloat("mz_scl", sclZ);
    prefs.end();

    compass.setCalibration(offX, offY, offZ, sclX, sclY, sclZ);

    Serial.println("\n>> [THANH CONG HOAN HAO] KET QUA HI HIEU CHUAN:");
    Serial.printf("   Hard-Iron Offset: X=%.1f, Y=%.1f, Z=%.1f LSB\n", offX, offY, offZ);
    Serial.printf("   Soft-Iron Scale:  X=%.3f, Y=%.3f, Z=%.3f\n", sclX, sclY, sclZ);
    Serial.printf("   Ban kinh Field r: %.1f LSB | Mau: %d\n", radius, N);
    Serial.println(">> Da luu Flash NVS! Ap dung ngay lap tuc.\n");
}

void loadCompassFromFlash() {
    prefs.begin("calib", true);
    if (prefs.isKey("mx_off")) {
        float ox = prefs.getFloat("mx_off", 0.0f);
        float oy = prefs.getFloat("my_off", 0.0f);
        float oz = prefs.getFloat("mz_off", 0.0f);
        float sx = prefs.getFloat("mx_scl", 1.0f);
        float sy = prefs.getFloat("my_scl", 1.0f);
        float sz = prefs.getFloat("mz_scl", 1.0f);
        compass.setCalibration(ox, oy, oz, sx, sy, sz);
        Serial.printf("[NVS] Load Mag Calib: Off(%.1f, %.1f, %.1f) | Scale(%.3f, %.3f, %.3f)\n", ox, oy, oz, sx, sy, sz);
    } else {
        Serial.println("[!] Chua co Calib La ban trong Flash. Bam 'c' de Calib.");
    }
    prefs.end();
}

// =============================================================================
// SETUP
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n=======================================================");
    Serial.println("  FC ESP32-S3: TEST BENCH FULL CALIB & ESEKF 9-STATE");
    Serial.println("=======================================================");

    // 1. Khởi tạo ICM20602 (SPI)
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    delay(100);
    if (!imu.begin()) {
        Serial.println("[ERROR] Khong tim thay IMU ICM20602! Kiem tra SPI.");
    } else {
        Serial.println("[OK] ICM20602 SPI khoi tao thanh cong.");
        loadAccelFromFlash(); // Nạp calib Accel
        loadGyroFromFlash();  // Nạp calib Gyro
    }

    // 2. Khởi tạo QMC5883P (I2C)
    if (!compass.begin(I2C_SDA_PIN, I2C_SCL_PIN)) {
        Serial.println("[ERROR] Khong tim thay QMC5883P! Kiem tra I2C (SDA=21, SCL=36).");
    } else {
        Serial.println("[OK] QMC5883P I2C khoi tao thanh cong.");
        loadCompassFromFlash(); // Nạp calib La bàn
    }

    // In menu hướng dẫn phím bấm
    Serial.println("\n-------------------------------------------------------");
    Serial.println("DANH SACH PHIM DIEU KHIEN & CALIB:");
    Serial.println("  'c' -> CALIB LA BAN: Sphere Fit 3D trong 30 giay");
    Serial.println("  'g' -> CALIB GYROSCOPE: Giu yen drone trong 2 giay");
    Serial.println("  'a' -> CALIB ACCELEROMETER: Dat phang drone trong 3 giay");
    Serial.println("  '1' -> CHE DO SERIAL PLOTTER (Xem do thi Ctrl+Shift+L)");
    Serial.println("  '2' -> CHE DO WEB DASHBOARD ($EKF,... qua Web Serial)");
    Serial.println("  '3' -> CHE DO DEBUG TEXT (In chi tiet goc & NIS)");
    Serial.println("  'r' -> RESET goc ESEKF (Cold-start lai ban dau)");
    Serial.println("-------------------------------------------------------\n");

    lastLoopTime_us = micros();
}

// =============================================================================
// VÒNG LẶP CHÍNH (500Hz ESEKF ESTIMATION)
// =============================================================================
void loop() {
    // 1. Nhận lệnh từ Serial Monitor
    if (Serial.available() > 0) {
        char ch = Serial.read();
        if (ch == 'c' || ch == 'C') {
            runSphereFitCalibration();
            ekfInitialized = false; // Reset ESEKF sau calib
        } else if (ch == 'g' || ch == 'G') {
            runGyroCalibration();
            ekfInitialized = false;
        } else if (ch == 'a' || ch == 'A') {
            runAccelCalibration();
            ekfInitialized = false;
        } else if (ch == '1') {
            outputMode = 1;
            Serial.println("[MODE 1] Mo Serial Plotter (Tools -> Serial Plotter)");
        } else if (ch == '2') {
            outputMode = 2;
            Serial.println("[MODE 2] Phat luong $EKF cho Web Dashboard");
        } else if (ch == '3') {
            outputMode = 3;
            Serial.println("[MODE 3] In Debug Text");
        } else if (ch == 'r' || ch == 'R') {
            ekfInitialized = false;
            Serial.println("[RESET] Cold-start lai goc ESEKF");
        }
    }

    // 2. Tính chu kỳ dt chuẩn xác 500Hz (2ms)
    uint32_t now_us = micros();
    float dt = (now_us - lastLoopTime_us) * 1e-6f;
    if (dt < 0.002f) return;
    lastLoopTime_us = now_us;
    if (dt > 0.02f) dt = 0.002f;

    // 3. Đọc dữ liệu cảm biến ĐÃ QUA HIỆU CHUẨN
    ICM20602_Data imuData = imu.readAll();         // Đã trừ Bias Accel & Gyro
    QMC5883P_Data magData = compass.readCalibrated(); // Đã trừ Hard-iron & nhân Soft-iron

    // 4. Cold-start ESEKF (chạy 1 lần duy nhất)
    if (!ekfInitialized) {
        ekf.initAttitude(
            imuData.accelX, imuData.accelY, imuData.accelZ,
            magData.x, magData.y, magData.z,
            MAG_DECLINATION_DEG
        );
        ekfInitialized = true;
    }

    // 5. PREDICT 500Hz (Gyro rad/s)
    float gx_rad = imuData.gyroX * (PI / 180.0f);
    float gy_rad = imuData.gyroY * (PI / 180.0f);
    float gz_rad = imuData.gyroZ * (PI / 180.0f);
    ekf.predict(gx_rad, gy_rad, gz_rad, dt);

    // 6. UPDATE ACCEL 500Hz (g)
    ekf.updateAccel(imuData.accelX, imuData.accelY, imuData.accelZ);

    // 7. UPDATE MAG (Tối đa 10Hz, tự điều tiết và có Spin Gate)
    ekf.updateMag(magData.x, magData.y, magData.z, imuData.gyroZ, millis());

    // 8. Trích xuất góc đầu ra
    float roll, pitch, yaw;
    ekf.getEulerDeg(roll, pitch, yaw);

    // 9. In kết quả chu kỳ 30Hz (33ms)
    if (millis() - lastPrintTime_ms >= 33) {
        lastPrintTime_ms = millis();
        const ESEKF_Diagnostics& diag = ekf.getDiagnostics();

        if (outputMode == 1) {
            // Xem đồ thị sắc nét trên Arduino IDE Serial Plotter (Ctrl + Shift + L)
            Serial.printf("Roll:%.2f Pitch:%.2f Yaw:%.2f NIS_Accel:%.3f NIS_Mag:%.3f Target_NIS:0.67\n",
                          roll, pitch, yaw, diag.accel.meanNis, diag.mag.meanNis);
        }
        else if (outputMode == 2) {
            // Định dạng cho Web Dashboard ESEKF_Tuning_Dashboard.html
            Serial.printf("$EKF,%.2f,%.2f,%.2f,%.3f,%.3f,%u,%u\n",
                          roll, pitch, yaw, diag.accel.meanNis, diag.mag.meanNis,
                          diag.accelHardGateRejects, diag.mag.rejected);
        }
        else if (outputMode == 3) {
            Serial.printf("[ESEKF] R:%6.1f P:%6.1f Y:%6.1f | NIS_A:%.2f NIS_M:%.2f | Rej_A:%u Rej_M:%u | Spin:%s\n",
                          roll, pitch, yaw, diag.accel.meanNis, diag.mag.meanNis,
                          diag.accelHardGateRejects, diag.mag.rejected,
                          (diag.magBlockedBySpinGate > 0) ? "LOCKED" : "OK");
        }
    }
}
