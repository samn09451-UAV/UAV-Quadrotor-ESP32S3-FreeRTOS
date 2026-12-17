#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>

// Nạp file cấu hình chung của dự án (định nghĩa chân SPI ICM20602)
#include "../src/config/Config.h"

// Nạp trực tiếp driver IMU ICM-20602
#include "../src/sensors/ICM20602.h"
#include "../src/sensors/ICM20602.cpp"

// Nạp thuật toán ESEKF 9-state & QuatMath
#include "../src/estimation/QuatMath.h"
#include "../src/estimation/ESEKF_Attitude.h"
#include "../src/estimation/ESEKF_Attitude.cpp"

/**
 * =============================================================================
 *   CHƯƠNG TRÌNH KIỂM THỬ THUẬT TOÁN ESEKF (CHẾ ĐỘ IMU 6 TRỤC - KHÔNG CÓ LA BÀN)
 * =============================================================================
 *
 *  MỤC ĐÍCH:
 *  - Kiểm tra, theo dõi và tinh chỉnh thuật toán Error-State EKF (ESEKF) ước lượng
 *    thái độ 3D (Roll, Pitch, Yaw) khi hệ thống CHỈ CÓ CẢM BIẾN QUÁN TÍNH ICM-20602.
 *  - Không phụ thuộc, không khởi tạo và không gọi bất kỳ lệnh nào liên quan tới La bàn (I2C/QMC5883P).
 *
 *  ĐẶC ĐIỂM VẬT LÝ KHI CHỈ DÙNG IMU (6-DOF IMU ONLY):
 *  1. ROLL & PITCH:
 *     - Được sửa sai (correct) liên tục ở 500Hz dựa vào vector trọng lực 1.0g của Accelerometer.
 *     - Hoàn toàn KHÔNG BỊ TRÔI (No drift), đáp ứng nhanh và chính xác tuyệt đối.
 *     - ESEKF tự động ước lượng trôi lệch tĩnh Gyro Bias trục X và Y.
 *  2. YAW (HEADING):
 *     - Vì vector trọng lực song song trục Z khi bay bằng, trọng lực KHÔNG THỂ quan sát được góc xoay Yaw.
 *     - Góc Yaw được tính toán bằng cách tích phân vận tốc góc trục Z (Gyro Odometry / Dead Reckoning).
 *     - Khi không có la bàn, Gyro Bias Z không thể tự học qua quan sát. Do đó, việc Calibrate tĩnh Gyro
 *       lúc khởi động hoặc bấm lệnh 'c' là cực kỳ quan trọng để triệt tiêu trôi dạt (drift) của Yaw.
 *     - Cung cấp phím 'z' (Tare / Zero Yaw) để đưa góc Yaw về 0 độ bất cứ lúc nào.
 *
 *  TẦN SỐ CHU KỲ:
 *  - Vòng lặp chính chạy chuẩn 500Hz (chu kỳ dt = 2.0ms / 2000us).
 * =============================================================================
 */

// Khởi tạo đối tượng phần cứng
ICM20602 imu(ICM_CS_PIN);
Preferences prefs;

// Tham số và bộ lọc ESEKF
ESEKF_Params ekfParams;
ESEKF_Attitude esekf(ekfParams);

// Biến quản lý thời gian
uint32_t lastLoopTime = 0;
uint32_t lastPlotterTime = 0;
uint32_t lastTextLogTime = 0;

// Chế độ hiển thị: true = Serial Plotter (đồ thị), false = Serial Monitor (văn bản)
bool isPlotterMode = true;

// Độ lệch bù góc Yaw (Tare/Zero Yaw)
float yawTareOffset_deg = 0.0f;

// =============================================================================
// CÁC HÀM TIỆN ÍCH VÀ HIỂN THỊ
// =============================================================================
void printHelp() {
    Serial.println("\n==========================================================================");
    Serial.println("     LENH DIEU KHIEN TEST ESEKF (CHE DO IMU 6-DOF - KHONG LA BAN)");
    Serial.println("==========================================================================");
    Serial.println("  z          : ZERO YAW (Tare) -> Dat goc Yaw hien tai ve 0 do");
    Serial.println("  mode       : Chuyen doi qua lai giua Serial Plotter <-> Text Monitor");
    Serial.println("  p          : Xem bang thong so Params, Diagnostics va Gyro Biases");
    Serial.println("  profile    : Tu dong do do lech chuan nhiễu thuc te cua IMU trong 3 giay");
    Serial.println("  c          : Calib toan dien Gyro + Accel (De drone nam phang yen trong 3s)");
    Serial.println("  cg         : Calib nhanh chi Gyro (De yen drone bat ky goc nao trong 1.5s)");
    Serial.println("  r          : Reset toan bo bo loc ESEKF ve can chinh ban dau");
    Serial.println("  resetnis   : Xoa bo dem NIS gia toc ke de theo doi lai tu dau");
    Serial.println("  qa <val>   : Dat R_accel sigma (g) [VD: qa 0.08] -> Muc tieu aNIS ~ 0.60-0.67");
    Serial.println("  qg <val>   : Dat Q_gyro ARW (deg/sqrt(s)) [VD: qg 0.50]");
    Serial.println("  qbg <val>  : Dat Q_bias_g walk (dps/sqrt(s)) [VD: qbg 0.003]");
    Serial.println("  adapt <val>: Dat he so soft adaptive noise khi bay [VD: adapt 50.0]");
    Serial.println("  glow <val> : Dat nguong accelGateLow_g [VD: glow 0.60]");
    Serial.println("  ghigh <val>: Dat nguong accelGateHigh_g [VD: ghigh 1.40]");
    Serial.println("  gate <val> : Dat Chi-squared Gate [VD: gate 25.0] (5-sigma)");
    Serial.println("  help       : In lai menu huong dan nay");
    Serial.println("==========================================================================\n");
}

void printCurrentStatus() {
    const ESEKF_Params& p = esekf.getParams();
    const ESEKF_Diagnostics& d = esekf.getDiagnostics();

    float roll, pitch, rawYaw;
    esekf.getEulerDeg(roll, pitch, rawYaw);
    float yaw = rawYaw - yawTareOffset_deg;
    while (yaw > 180.0f) yaw -= 360.0f;
    while (yaw <= -180.0f) yaw += 360.0f;

    float bgx, bgy, bgz;
    esekf.getGyroBias(bgx, bgy, bgz);

    float ax_b, ay_b, az_b;
    imu.getAccelBias(ax_b, ay_b, az_b);
    float gx_b, gy_b, gz_b;
    imu.getGyroBias(gx_b, gy_b, gz_b);

    Serial.println("\n=================== BANG THONG SO TUNING ESEKF (6 TRUC IMU) ===================");
    Serial.printf("  [1. GOC THAI DO HIEN TAI]\n");
    Serial.printf("    Roll : %6.2f deg | Pitch : %6.2f deg | Yaw : %6.2f deg (Tare Offset: %.2f)\n",
                  roll, pitch, yaw, yawTareOffset_deg);

    Serial.printf("\n  [2. NHOM THONG SO COT LOI CAN TUNING (3 THAM SO QUAN TRONG NHAT)]\n");
    Serial.printf("    (1) R_accel  (accelNoise_g)             : %.4f g            [Chinh bang: qa <val>]\n", p.accelNoise_g);
    Serial.printf("        -> aNIS hien tai : %.3f (Muc tieu ly tuong: 0.60 - 0.67) | Rej: %.1f%%\n",
                  d.accel.meanNis, 100.0f * d.accel.rejectRatio());
    Serial.printf("    (2) Q_gyro   (gyroNoiseArw_degPerSqrtS) : %.4f deg/sqrt(s) [Chinh bang: qg <val>]\n", p.gyroNoiseArw_degPerSqrtS);
    Serial.printf("    (3) Q_bias_g (gyroBiasWalk_dpsPerSqrtS) : %.5f dps/sqrt(s) [Chinh bang: qbg <val>]\n", p.gyroBiasWalk_dpsPerSqrtS);

    Serial.printf("\n  [3. NHOM GATE & ADAPTIVE CHONG NHIEU RUNG KHI BAY (4 THAM SO)]\n");
    Serial.printf("    (4) accelGateLow_g                      : %.2f g            [Chinh bang: glow <val>]\n", p.accelGateLow_g);
    Serial.printf("    (5) accelGateHigh_g                     : %.2f g            [Chinh bang: ghigh <val>]\n", p.accelGateHigh_g);
    Serial.printf("        -> So lan loai bo do |a| ngoai gate : %u lan\n", d.accelHardGateRejects);
    Serial.printf("    (6) accelAdaptGain                      : %.1f              [Chinh bang: adapt <val>]\n", p.accelAdaptGain);
    Serial.printf("    (7) innovationGate (Chi-squared Gate)   : %.1f (%.1f-sigma)   [Chinh bang: gate <val>]\n",
                  p.innovationGate, sqrtf(p.innovationGate));

    Serial.printf("\n  [4. NHOM BAT DINH BAN DAU CUA P (2 THAM SO - MAC DINH)]\n");
    Serial.printf("    (8) initAttitudeSigma_deg               : %.2f deg\n", p.initAttitudeSigma_deg);
    Serial.printf("    (9) initGyroBiasSigma_dps               : %.2f deg/s\n", p.initGyroBiasSigma_dps);

    Serial.printf("\n  [5. UOC LUONG GYRO BIAS TRONG ESEKF]\n");
    Serial.printf("    EKF Bias X : %6.3f deg/s (Duoc Accel sua lien tuc)\n", bgx * QM_RAD2DEG);
    Serial.printf("    EKF Bias Y : %6.3f deg/s (Duoc Accel sua lien tuc)\n", bgy * QM_RAD2DEG);
    Serial.printf("    EKF Bias Z : %6.3f deg/s (Khong co la ban -> Giu nguyen)\n", bgz * QM_RAD2DEG);

    Serial.printf("\n  [6. OFFSETS PHAN CUNG TRONG CHIP ICM-20602]\n");
    Serial.printf("    Accel Static Bias : X=%.4fg, Y=%.4fg, Z=%.4fg\n", ax_b, ay_b, az_b);
    Serial.printf("    Gyro Static Bias  : X=%.4fdps, Y=%.4fdps, Z=%.4fdps\n", gx_b, gy_b, gz_b);

    Serial.printf("\n  [7. CAC THONG SO LA BAN DA DUOC VO HIEU HOA HOAN TOAN (8 THAM SO)]\n");
    Serial.printf("    magNoise_norm, magBiasWalk, initMagBias, spinThreshold, settleDelay,\n");
    Serial.printf("    blackoutMax, magFuseMinDt, magBiasLimit -> (KHONG SU DUNG)\n");
    Serial.println("===============================================================================\n");
}

// Hàm đo độ lệch chuẩn thực tế khi drone để yên
void runAutoNoiseProfiler() {
    Serial.println("\n[PROFILER] DANG THU THAP 600 MAU TRONG 3 GIAY (VUI LONG DE YEN DRONE)...");
    const int SAMPLES = 600;
    float gx_arr[SAMPLES], gy_arr[SAMPLES], gz_arr[SAMPLES];
    float ax_arr[SAMPLES], ay_arr[SAMPLES], az_arr[SAMPLES];

    for (int i = 0; i < SAMPLES; i++) {
        ICM20602_Data d = imu.readAll();
        gx_arr[i] = d.gyroX;  gy_arr[i] = d.gyroY;  gz_arr[i] = d.gyroZ;
        ax_arr[i] = d.accelX; ay_arr[i] = d.accelY; az_arr[i] = d.accelZ;
        delay(5);
    }

    float mean_gx = 0, mean_gy = 0, mean_gz = 0;
    float mean_ax = 0, mean_ay = 0, mean_az = 0;
    for (int i = 0; i < SAMPLES; i++) {
        mean_gx += gx_arr[i]; mean_gy += gy_arr[i]; mean_gz += gz_arr[i];
        mean_ax += ax_arr[i]; mean_ay += ay_arr[i]; mean_az += az_arr[i];
    }
    mean_gx /= SAMPLES; mean_gy /= SAMPLES; mean_gz /= SAMPLES;
    mean_ax /= SAMPLES; mean_ay /= SAMPLES; mean_az /= SAMPLES;

    float var_gx = 0, var_gy = 0, var_gz = 0;
    float var_ax = 0, var_ay = 0, var_az = 0;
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

    Serial.println("\n================ KET QUA PHAN TICH NHIEU IMU ================");
    Serial.printf("  Gyro Noise  (Sigma thuc te): %.4f deg/s\n", sigma_g);
    Serial.printf("  Accel Noise (Sigma thuc te): %.4f g\n", sigma_a);
    Serial.println("  -> DE XUAT CAU HINH ESEKF_Params:");
    Serial.printf("     ekfParams.accelNoise_g = %.4f (hoac nhan 1.3 - 1.5 neu bay co rung dong)\n", sigma_a);
    Serial.printf("     ekfParams.gyroNoiseArw_degPerSqrtS = %.4f\n", sigma_g);
    Serial.println("=============================================================\n");
}

// Calib toàn diện: Gyro + Accel (Yêu cầu đặt phẳng cân bằng)
void runFullCalib() {
    Serial.println("\n[CALIB] 1. Bat dau calib Gyro (Giu yen drone hoan toan trong 2 giay)...");
    imu.calibrateGyro(2000);
    delay(500);

    Serial.println("[CALIB] 2. Bat dau calib Accel Level (Giu drone nam thang bang phang trong 2 giay)...");
    imu.calibrateAccel(2000);

    float ax, ay, az;
    imu.getAccelBias(ax, ay, az);
    float gx, gy, gz;
    imu.getGyroBias(gx, gy, gz);

    // Lưu vào bộ nhớ flash NVS
    prefs.begin("calib", false);
    prefs.putFloat("ax", ax);
    prefs.putFloat("ay", ay);
    prefs.putFloat("az", az);
    prefs.putFloat("gx", gx);
    prefs.putFloat("gy", gy);
    prefs.putFloat("gz", gz);
    prefs.end();

    Serial.println("[CALIB] Hoan tat calib Gyro & Accel va da luu vao NVS Flash!");

    // Căn chỉnh lại ESEKF
    delay(100);
    ICM20602_Data d = imu.readAll();
    esekf.initAttitude(d.accelX, d.accelY, d.accelZ);
    yawTareOffset_deg = 0.0f;
    Serial.println("[CALIB] Da can chinh lai ESEKF voi thong so moi.");
}

// Calib nhanh chỉ Gyro (Không cần đặt phẳng, chỉ cần đứng yên)
void runGyroOnlyCalib() {
    Serial.println("\n[CALIB] Bat dau calib nhanh Gyro (Giu yen drone trong 1.5 giay)...");
    imu.calibrateGyro(1500);

    float gx, gy, gz;
    imu.getGyroBias(gx, gy, gz);

    prefs.begin("calib", false);
    prefs.putFloat("gx", gx);
    prefs.putFloat("gy", gy);
    prefs.putFloat("gz", gz);
    prefs.end();

    Serial.println("[CALIB] Calib nhanh Gyro hoan tat va da luu vao NVS Flash!");
}

// Xử lý các lệnh từ Serial Console
void handleSerialCommands() {
    if (Serial.available() > 0) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() == 0) return;

        ESEKF_Params p = esekf.getParams();

        if (input.equalsIgnoreCase("z")) {
            // ZERO YAW (Tare): Lấy góc Yaw ESEKF hiện tại làm mốc 0
            float r, pt, y;
            esekf.getEulerDeg(r, pt, y);
            yawTareOffset_deg = y;
            Serial.printf("[ZERO YAW] Da Tare goc Yaw ve 0.00 deg (Offset goc: %.2f deg)!\n", yawTareOffset_deg);
        } else if (input.equalsIgnoreCase("p")) {
            printCurrentStatus();
        } else if (input.equalsIgnoreCase("mode")) {
            isPlotterMode = !isPlotterMode;
            Serial.printf("[MODE] Da chuyen sang: %s\n", isPlotterMode ? "Serial Plotter (Graph)" : "Text Monitor (Bang so)");
        } else if (input.equalsIgnoreCase("resetnis")) {
            esekf.resetDiagnostics();
            Serial.println("[OK] Da reset bo dem chẩn đoán Accel NIS ve 0 de do lai!");
        } else if (input.equalsIgnoreCase("profile")) {
            runAutoNoiseProfiler();
        } else if (input.equalsIgnoreCase("c")) {
            runFullCalib();
        } else if (input.equalsIgnoreCase("cg")) {
            runGyroOnlyCalib();
        } else if (input.equalsIgnoreCase("r")) {
            ICM20602_Data d = imu.readAll();
            esekf.initAttitude(d.accelX, d.accelY, d.accelZ);
            yawTareOffset_deg = 0.0f;
            Serial.println("[RESET] Da reset bo loc ESEKF ve can chinh ban dau!");
        } else if (input.startsWith("qa ") || input.startsWith("QA ")) {
            p.accelNoise_g = input.substring(3).toFloat();
            esekf.setParams(p);
            esekf.resetDiagnostics();
            Serial.printf("[PARAM] R_accel = %.4f g (Da reset NIS de theo doi lai)\n", p.accelNoise_g);
        } else if (input.startsWith("qg ") || input.startsWith("QG ")) {
            p.gyroNoiseArw_degPerSqrtS = input.substring(3).toFloat();
            esekf.setParams(p);
            Serial.printf("[PARAM] Q_gyro ARW = %.4f deg/sqrt(s)\n", p.gyroNoiseArw_degPerSqrtS);
        } else if (input.startsWith("qbg ") || input.startsWith("QBG ")) {
            p.gyroBiasWalk_dpsPerSqrtS = input.substring(4).toFloat();
            esekf.setParams(p);
            Serial.printf("[PARAM] Q_bias_g walk = %.5f dps/sqrt(s)\n", p.gyroBiasWalk_dpsPerSqrtS);
        } else if (input.startsWith("adapt ") || input.startsWith("ADAPT ")) {
            p.accelAdaptGain = input.substring(6).toFloat();
            esekf.setParams(p);
            Serial.printf("[PARAM] accelAdaptGain = %.1f\n", p.accelAdaptGain);
        } else if (input.startsWith("glow ") || input.startsWith("GLOW ")) {
            p.accelGateLow_g = input.substring(5).toFloat();
            esekf.setParams(p);
            Serial.printf("[PARAM] accelGateLow_g = %.2f g\n", p.accelGateLow_g);
        } else if (input.startsWith("ghigh ") || input.startsWith("GHIGH ")) {
            p.accelGateHigh_g = input.substring(6).toFloat();
            esekf.setParams(p);
            Serial.printf("[PARAM] accelGateHigh_g = %.2f g\n", p.accelGateHigh_g);
        } else if (input.startsWith("gate ") || input.startsWith("GATE ")) {
            p.innovationGate = input.substring(5).toFloat();
            esekf.setParams(p);
            esekf.resetDiagnostics();
            Serial.printf("[PARAM] Chi-squared Gate = %.1f (%.1f-sigma)\n", p.innovationGate, sqrtf(p.innovationGate));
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

    Serial.println("\n================================================================");
    Serial.println("  KHOI DONG HE THONG TEST ESEKF 9-STATE (IMU 6-DOF ONLY)");
    Serial.println("================================================================");

    // 1. Khởi tạo bus SPI cho IMU ICM-20602
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    delay(100);

    if (!imu.begin()) {
        Serial.println("[ERROR] Khong tim thay IMU ICM-20602 qua bus SPI!");
        Serial.println("[ERROR] Vui long kiem tra lai day noi cac chan: CS, MOSI, MISO, SCLK.");
        while (1) {
            delay(500);
        }
    }
    Serial.println("[OK] Da ket noi IMU ICM-20602 thanh cong.");

    // 2. Tải thông số hiệu chuẩn từ bộ nhớ Flash NVS & Tự động Calib Gyro
    prefs.begin("calib", true);
    float ax = prefs.getFloat("ax", 0.0f);
    float ay = prefs.getFloat("ay", 0.0f);
    float az = prefs.getFloat("az", 0.0f);
    bool hasAccelCalib = prefs.isKey("ax");
    prefs.end();

    if (hasAccelCalib) {
        imu.setAccelBias(ax, ay, az);
        Serial.printf("[OK] Da nap Accel Level Bias tu Flash NVS: [%.4f, %.4f, %.4f] g\n", ax, ay, az);
    } else {
        Serial.println("[CANH BAO] CHUA CO DU LIEU CALIB ACCEL TRONG FLASH NVS!");
        Serial.println("          -> Vui long dat drone nam phang roi go chu 'c' vao Serial de Calib.");
    }

    // Con quay Gyro rất nhạy cảm với nhiệt độ môi trường lúc cắm nguồn,
    // nên luôn luôn tự động lấy mẫu tĩnh 1.5s lúc boot để triệt tiêu trôi lệch Yaw.
    Serial.println("[INFO] DANG TU DONG CALIB TINH GYRO TRONG 1.5s (HAY GIU YEN BO MACH)...");
    imu.calibrateGyro(1500);
    float gx, gy, gz;
    imu.getGyroBias(gx, gy, gz);
    prefs.begin("calib", false);
    prefs.putFloat("gx", gx);
    prefs.putFloat("gy", gy);
    prefs.putFloat("gz", gz);
    prefs.end();
    Serial.printf("[OK] Calib Gyro luc boot thanh cong! Bias: X=%.4f | Y=%.4f | Z=%.4f (deg/s)\n", gx, gy, gz);

    // 3. Khóa trạng thái Mag trong ESEKF_Params vì không có la bàn
    ekfParams.magBiasWalk_normPerSqrtS = 0.0f; // Tránh khuếch đại bất định mag bias
    ekfParams.initMagBiasSigma_norm = 0.0001f;
    esekf.setParams(ekfParams);

    // 4. Căn chỉnh góc ban đầu (Cold-Start Alignment từ Accelerometer)
    delay(300);
    ICM20602_Data imuInit = imu.readAll();
    esekf.initAttitude(imuInit.accelX, imuInit.accelY, imuInit.accelZ);
    yawTareOffset_deg = 0.0f;
    Serial.println("[OK] Bo loc ESEKF da can chinh goc ban dau tu trong luc (Yaw mac dinh = 0.0 deg).");

    printHelp();
    printCurrentStatus();

    lastLoopTime = micros();
}

// =============================================================================
// LOOP CHÍNH (ĐIỀU TIẾT CHU KỲ CHUẨN 500Hz = 2000us)
// =============================================================================
void loop() {
    // 1. Nhận và xử lý lệnh từ Serial Console
    handleSerialCommands();

    // 2. Điều tiết chu kỳ 500Hz (2000 microgiây)
    const uint32_t LOOP_PERIOD_US = 2000;
    uint32_t now = micros();
    if (now - lastLoopTime < LOOP_PERIOD_US) {
        return; // Chưa tới nhịp chu kỳ tiếp theo
    }

    float dt = (now - lastLoopTime) * 1e-6f;
    lastLoopTime = now;
    if (dt <= 0.0f || dt > 0.05f) {
        dt = 0.002f; // Giới hạn an toàn chống jitter thời gian
    }

    // 3. Đọc dữ liệu từ IMU ICM-20602 qua SPI
    ICM20602_Data imuData = imu.readAll();

    // 4. BƯỚC 1: DỰ ĐOÁN (PREDICT 500Hz)
    // Tích phân vận tốc góc (đổi từ deg/s sang rad/s) và lan truyền hiệp phương sai P
    esekf.predict(imuData.gyroX * QM_DEG2RAD,
                  imuData.gyroY * QM_DEG2RAD,
                  imuData.gyroZ * QM_DEG2RAD,
                  dt);

    // 5. BƯỚC 2: CẬP NHẬT GIA TỐC KẾ (UPDATE ACCEL 500Hz)
    // Sửa sai góc Roll & Pitch qua hướng vector trọng lực 1g
    // Đồng thời học và bù trừ Gyro Bias trục X và Y
    esekf.updateAccel(imuData.accelX, imuData.accelY, imuData.accelZ);

    // LƯU Ý: KHÔNG GỌI updateMag() VÌ HIỆN TẠI KHÔNG CÓ CẢM BIẾN LA BÀN

    // 6. Lấy kết quả ước lượng góc Euler (ZYX)
    float roll, pitch, rawYaw;
    esekf.getEulerDeg(roll, pitch, rawYaw);

    // Tính góc Yaw sau khi bù điểm 0 (Tare Offset)
    float yaw = rawYaw - yawTareOffset_deg;
    while (yaw > 180.0f) yaw -= 360.0f;
    while (yaw <= -180.0f) yaw += 360.0f;

    // Lấy Gyro Bias ước lượng
    float bgx, bgy, bgz;
    esekf.getGyroBias(bgx, bgy, bgz);

    const ESEKF_Diagnostics& diag = esekf.getDiagnostics();

    // 7. XUẤT DỮ LIỆU RA SERIAL
    uint32_t currentMillis = millis();

    if (isPlotterMode) {
        // Xuất ở tần số 50Hz (mỗi 20ms) cho Serial Plotter đồ thị mượt mà
        if (currentMillis - lastPlotterTime >= 20) {
            lastPlotterTime = currentMillis;
            Serial.printf("Roll:%.2f Pitch:%.2f Yaw:%.2f AccelNIS:%.2f TargetNIS:0.63 BiasX:%.3f BiasY:%.3f\n",
                          roll, pitch, yaw,
                          diag.accel.meanNis,
                          bgx * QM_RAD2DEG,
                          bgy * QM_RAD2DEG);
        }
    } else {
        // Xuất ở tần số 10Hz (mỗi 100ms) cho Text Monitor bảng số dễ đọc
        if (currentMillis - lastTextLogTime >= 100) {
            lastTextLogTime = currentMillis;

            float accelNorm = sqrtf(imuData.accelX * imuData.accelX +
                                    imuData.accelY * imuData.accelY +
                                    imuData.accelZ * imuData.accelZ);

            Serial.printf("[IMU-EKF] R:%6.2f | P:%6.2f | Y:%6.2f || aNIS:%4.2f (Rej:%4.1f%%) || Bias:[X:%5.2f, Y:%5.2f] dps || |a|:%.2fg\n",
                          roll, pitch, yaw,
                          diag.accel.meanNis,
                          100.0f * diag.accel.rejectRatio(),
                          bgx * QM_RAD2DEG,
                          bgy * QM_RAD2DEG,
                          accelNorm);
        }
    }
}
