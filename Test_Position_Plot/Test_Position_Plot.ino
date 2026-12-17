/**
 * =============================================================================
 *   CHƯƠNG TRÌNH KIỂM THỬ: HIỂN THỊ ĐỒ THỊ CHUYỂN ĐỘNG NGANG VÀ DỌC (KALMAN 2D)
 * =============================================================================
 *
 *  MỤC ĐÍCH:
 *  1. Kiểm tra thuật toán Kalman 2D v1.5 (ước lượng Vị trí, Vận tốc, Bias gia tốc).
 *  2. Hiển thị đồ thị thời gian thực qua Arduino IDE Serial Plotter (Ctrl + Shift + L)
 *     khi drone di chuyển theo các trục:
 *     - TRỤC DỌC  (North - Pitch axis): Cầm drone đẩy TIẾN / LÙI trên bàn.
 *     - TRỤC NGANG (East  - Roll axis) : Cầm drone dạt TRÁI / PHẢI trên bàn.
 *     - MÔ PHỎNG  (Simulation Demo)   : Tự động chạy quỹ đạo hình sin có nhiễu để
 *                                       quan sát khả năng khử nhiễu & bù bias.
 *
 *  CÁC CHẾ ĐỘ HIỂN THỊ ĐỒ THỊ (SERIAL PLOTTER):
 *    [1] Đồ thị Trục DỌC   : Pos_Doc (m), Vel_Doc (m/s), Acc_Doc (m/s²), Bias_Doc (m/s²)
 *    [2] Đồ thị Trục NGANG : Pos_Ngang (m), Vel_Ngang (m/s), Acc_Ngang (m/s²), Bias_Ngang (m/s²)
 *    [3] Hợp nhất 2 TRỤC   : Pos_Doc (m), Vel_Doc (m/s), Pos_Ngang (m), Vel_Ngang (m/s)
 *    [4] GPS Thô vs Kalman : So sánh tín hiệu GPS nhảy bậc vs Kalman lọc mượt
 *    [5] Demo Mô phỏng     : Quỹ đạo mẫu kiểm chứng toán học không cần đẩy tay
 *
 *  PHÍM BẤM ĐIỀU KHIỂN (Gửi qua Serial Monitor hoặc phím tắt):
 *    '1' - '5' : Đổi chế độ đồ thị tức thì
 *    'r' / 'R' : Reset gốc tọa độ (0,0) ngay vị trí hiện tại
 *    'g' / 'G' : Giả lập bơm 1 gói GPS tại mốc hiện tại (kéo mốc Kalman trong phòng)
 *    'c' / 'C' : Calib tĩnh IMU 2 giây
 *    'm' / 'M' : Xem hướng dẫn
 *
 *  CÁCH DÙNG:
 *    1. Nạp code vào ESP32-S3 (Baudrate 115200).
 *    2. Mở Arduino IDE -> Tools -> Serial Plotter (hoặc phím tắt Ctrl + Shift + L).
 *    3. Chọn baudrate 115200 ở góc dưới Serial Plotter để xem đồ thị vẽ mượt mà.
 * =============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

// Nạp cấu hình phần cứng
#include "../src/config/Config.h"

// Nạp driver ICM-20602
#include "../src/sensors/ICM20602.h"
#include "../src/sensors/ICM20602.cpp"

// Nạp thuật toán ESEKF Attitude (ước lượng tư thế và ma trận xoay NED)
#include "../src/estimation/QuatMath.h"
#include "../src/estimation/ESEKF_Attitude.h"
#include "../src/estimation/ESEKF_Attitude.cpp"

// Nạp thuật toán Kalman 2D v1.5 vị trí & vận tốc
#include "../src/estimation/Kalman2D_Position.h"
#include "../src/estimation/Kalman2D_Position.cpp"

// Nạp driver GPS u-blox M10 (UART Serial2)
#include "../src/sensors/GPS_UBLOX.h"
#include "../src/sensors/GPS_UBLOX.cpp"

// -----------------------------------------------------------------------------
// KHỞI TẠO ĐỐI TƯỢNG PHẦN CỨNG & THUẬT TOÁN
// -----------------------------------------------------------------------------
ICM20602 imu(ICM_CS_PIN);
ESEKF_Params ekfParams;
ESEKF_Attitude ekf(ekfParams);

// 2 bộ lọc Kalman 2D v1.5 cho Trục Dọc (North/X) và Trục Ngang (East/Y)
// Khởi tạo: q_accel = 0.5f, r_gpsPos = 2.25f, r_gpsVel = 0.04f
Kalman2D_Position kalmanNorth(0.5f, 2.25f, 0.04f); // Trục Dọc (North)
Kalman2D_Position kalmanEast(0.5f, 2.25f, 0.04f);  // Trục Ngang (East)

// Quản lý mốc Home GPS (tọa độ gốc 0,0 mét)
static const double R_EARTH = 6371000.0;
double homeLat = 0.0, homeLon = 0.0;
float cosHomeLat = 1.0f;
bool homeFixed = false;

// Bộ lọc thông thấp LPF cho gia tốc IMU (khử rung động cơ học tần số cao)
float ax_lpf = 0.0f, ay_lpf = 0.0f, az_lpf = 1.0f;
const float ACC_LPF_ALPHA = 0.25f; // Hệ số lọc mượt

// Quản lý chế độ hiển thị
enum PlotMode {
    PLOT_ALL        = 0,   // [0] Toàn bộ dữ liệu cho App Monitor chuyên sâu
    PLOT_NORTH_AXIS = 1,   // [1] Trục Dọc (Tiến / Lùi)
    PLOT_EAST_AXIS  = 2,   // [2] Trục Ngang (Trái / Phải)
    PLOT_COMBINED   = 3,   // [3] Cả 2 trục song song
    PLOT_GPS_VS_KF  = 4,   // [4] So sánh GPS thô vs Kalman
    PLOT_SIMULATION = 5    // [5] Mô phỏng chuyển động toán học
};

PlotMode currentPlotMode = PLOT_COMBINED;

// Định thời gian
uint32_t lastLoopMicros = 0;
uint32_t lastPlotMillis = 0;
uint32_t simStartMillis = 0;
float simSimulatedGPS_N = 0.0f;
float simSimulatedGPS_E = 0.0f;
uint32_t lastSimGpsUpdateMs = 0;

// -----------------------------------------------------------------------------
// HÀM HỖ TRỢ: QUY ĐỔI TỌA ĐỘ GPS THÀNH MÉT (NED)
// -----------------------------------------------------------------------------
void convertGpsToLocalMeters(double lat, double lon, float &outN, float &outE) {
    if (!homeFixed) {
        outN = 0.0f;
        outE = 0.0f;
        return;
    }
    double dLat = (lat - homeLat) * (PI / 180.0);
    double dLon = (lon - homeLon) * (PI / 180.0);
    outN = (float)(dLat * R_EARTH);
    outE = (float)(dLon * R_EARTH * cosHomeLat);
}

// -----------------------------------------------------------------------------
// HÀM HIỂN THỊ MENU HƯỚNG DẪN
// -----------------------------------------------------------------------------
void printHelpMenu() {
    Serial.println("\n========================================================================");
    Serial.println("  KIEM TRA DO THI CHUYEN DONG DRONE (KALMAN 2D v1.5 - SERIAL PLOTTER)");
    Serial.println("========================================================================");
    Serial.println("  Che do do thi (Nhap so tren Serial de chuyen):");
    Serial.println("    [1] TRUC DOC   : Pos_Doc(m), Vel_Doc(m/s), Acc_Doc(m/s2), Bias_Doc(m/s2)");
    Serial.println("    [2] TRUC NGANG : Pos_Ngang(m), Vel_Ngang(m/s), Acc_Ngang(m/s2), Bias_Ngang(m/s2)");
    Serial.println("    [3] HOP NHAT   : Pos_Doc(m), Vel_Doc(m/s), Pos_Ngang(m), Vel_Ngang(m/s)");
    Serial.println("    [4] SO SANH    : GPS_Doc(m), Kalman_Doc(m), GPS_Ngang(m), Kalman_Ngang(m)");
    Serial.println("    [5] MO PHONG   : Tu dong chay quy dao hinh sin kiem chung toan hoc");
    Serial.println("  Phim tat hieu chuan (Calibration) & dieu khien:");
    Serial.println("    'a' : Calib Accel Level (Dat drone phang thang bang tren ban trong 3s)");
    Serial.println("    'c' : Calib Gyro Tinh (Giu drone dung yen tuyet doi trong 2s)");
    Serial.println("    'b' : Calib Toan Dien (Chay ca Gyro va Accel Level)");
    Serial.println("    'r' : Reset goc vi tri (0,0) tai cho");
    Serial.println("    'g' : Bom 1 moc GPS gia lap (Manual GPS Clamp)");
    Serial.println("    'm' : In lai menu nay");
    Serial.println("========================================================================");
    Serial.println("=> GHI CHU: Vao Arduino IDE -> Tools -> Serial Plotter de xem bieu do!");
    Serial.println("========================================================================\n");
}

// -----------------------------------------------------------------------------
// SETUP
// -----------------------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    delay(1500);

    printHelpMenu();

    // 1. Khoi tao SPI va ICM-20602
    Serial.println("[INIT] Dang ket noi ICM-20602 qua SPI...");
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    delay(100);

    if (!imu.begin()) {
        Serial.println("[LOI] Khong tim thay ICM-20602! Vui long kiem tra chan SPI.");
        while (1) delay(100);
    }
    Serial.println("[OK] ICM-20602 san sang.");

    // Calib tĩnh Gyro
    Serial.println("[CALIB] Dang calib Gyro (Xin giu yen drone trong 2 giay)...");
    imu.calibrateGyro(2000);
    float gx, gy, gz;
    imu.getGyroBias(gx, gy, gz);
    Serial.printf("[OK] Bias Gyro: X=%.4f, Y=%.4f, Z=%.4f (deg/s)\n", gx, gy, gz);

    // 2. Khoi tao GPS Serial2
    Serial.println("[INIT] Dang mo cong GPS UART2 115200 baud...");
    gps.begin(Serial2, GPS_BAUDRATE, GPS_RX_PIN, GPS_TX_PIN);
    Serial.println("[OK] GPS UART san sang.");

    // 3. Reset Kalman 2D
    kalmanNorth.reset();
    kalmanEast.reset();
    simStartMillis = millis();

    Serial.println("[SAN SANG] Hay mo Serial Plotter (Ctrl+Shift+L) de xem do thi!\n");
}

// -----------------------------------------------------------------------------
// CHẾ ĐỘ 1, 2, 3, 4: CHẠY THỜI GIAN THỰC BẰNG CẢM BIẾN THẬT (500Hz)
// -----------------------------------------------------------------------------
void runRealtimeSensorEstimation() {
    uint32_t nowMicros = micros();
    float dt = (nowMicros - lastLoopMicros) * 1e-6f;
    if (dt <= 0.0f || dt > 0.02f) dt = 0.002f; // Mac dinh 500Hz (2ms)
    lastLoopMicros = nowMicros;

    // 1. Đọc IMU 500Hz
    ICM20602_Data imuData = imu.readAll();

    // Lọc LPF gia tốc để khử rung động bàn tay / cơ học
    ax_lpf += (imuData.accelX - ax_lpf) * ACC_LPF_ALPHA;
    ay_lpf += (imuData.accelY - ay_lpf) * ACC_LPF_ALPHA;
    az_lpf += (imuData.accelZ - az_lpf) * ACC_LPF_ALPHA;

    // 2. Cập nhật ESEKF để ước lượng góc nghiêng chính xác
    ekf.predict(imuData.gyroX * (PI / 180.0f),
                imuData.gyroY * (PI / 180.0f),
                imuData.gyroZ * (PI / 180.0f),
                dt);
    ekf.updateAccel(ax_lpf, ay_lpf, az_lpf);

    float roll_deg, pitch_deg, yaw_deg;
    ekf.getEulerDeg(roll_deg, pitch_deg, yaw_deg);

    // 3. Xoay gia tốc từ hệ Body (máy bay) sang hệ NED (Trái Đất) bằng QUATERNION
    //    Lấy Quaternion trực tiếp từ ESEKF và chuẩn hóa trục (X tiến, Y trái -> -Y, Z lên -> -Z)
    float q[4];
    ekf.getQuaternion(q);

    float fx = ax_lpf;
    float fy = -ay_lpf;
    float fz = -az_lpf;

    float aN = 0.0f, aE = 0.0f, aD = 0.0f;
    rotateBodyVectorToNED(q, fx, fy, fz, aN, aE, aD);

    // Gia tốc hướng DỌC (North - m/s²): Đẩy tới (+) / Kéo lui (-)
    float accelNorth = aN * 9.80665f;

    // Gia tốc hướng NGANG (East - m/s²): Dạt phải (+) / Dạt trái (-)
    float accelEast  = aE * 9.80665f;

    // 4. Bước PREDICT của Kalman 2D v1.5 (chạy ở tần số 500Hz)
    kalmanNorth.predict(accelNorth, dt);
    kalmanEast.predict(accelEast, dt);

    // 5. Đọc gói GPS thật (nếu có tín hiệu vệ tinh)
    static float gpsN = 0.0f, gpsE = 0.0f;
    static float gpsVelN = 0.0f, gpsVelE = 0.0f;
    if (gps.read()) {
        if (gps.getFixType() >= 2) {
            // Chốt điểm Home lần đầu
            if (!homeFixed) {
                homeLat = gps.getLatitude();
                homeLon = gps.getLongitude();
                cosHomeLat = cos(homeLat * (PI / 180.0));
                homeFixed = true;
                kalmanNorth.reset();
                kalmanEast.reset();
            }

            // Quy đổi tọa độ GPS sang mét
            convertGpsToLocalMeters(gps.getLatitude(), gps.getLongitude(), gpsN, gpsE);
            gpsVelN = gps.getVelN();
            gpsVelE = gps.getVelE();

            // Bước UPDATE của Kalman 2D v1.5 (chạy ở tần số GPS ~5-10Hz)
            kalmanNorth.update(gpsN, gpsVelN);
            kalmanEast.update(gpsE, gpsVelE);
        }
    }

    // 6. XUẤT ĐỒ THỊ RA SERIAL PLOTTER (25Hz = mỗi 40ms, tần số tối ưu cho Serial Plotter)
    if (millis() - lastPlotMillis >= 40) {
        lastPlotMillis = millis();

        float posN  = kalmanNorth.getPosition();
        float velN  = kalmanNorth.getVelocity();
        float biasN = kalmanNorth.getBias();

        float posE  = kalmanEast.getPosition();
        float velE  = kalmanEast.getVelocity();
        float biasE = kalmanEast.getBias();

        switch (currentPlotMode) {
            case PLOT_ALL: {
                // Định dạng toàn diện cho App Monitor chuyên sâu (bao gồm cả Bias cảm biến)
                float bx, by, bz, gx, gy, gz;
                imu.getAccelBias(bx, by, bz);
                imu.getGyroBias(gx, gy, gz);
                Serial.printf("PN:%.3f,VN:%.3f,AN:%.3f,BN:%.3f,PE:%.3f,VE:%.3f,AE:%.3f,BE:%.3f,GN:%.2f,GE:%.2f,Sats:%u,Fix:%u,HDOP:%.2f,AX:%.4f,AY:%.4f,AZ:%.4f,GX:%.3f,GY:%.3f,GZ:%.3f\n",
                              posN, velN, accelNorth, biasN, posE, velE, accelEast, biasE, gpsN, gpsE, gps.getNumSV(), gps.getFixType(), gps.getHDOP(),
                              bx, by, bz, gx, gy, gz);
                break;
            }

            case PLOT_NORTH_AXIS:
                // Định dạng chuẩn Serial Plotter: Biến:GiáTrị
                Serial.printf("Pos_Doc(m):%.3f,Vel_Doc(m/s):%.3f,Acc_Doc(m/s2):%.3f,Bias_Doc:%.3f\n",
                              posN, velN, accelNorth, biasN);
                break;

            case PLOT_EAST_AXIS:
                Serial.printf("Pos_Ngang(m):%.3f,Vel_Ngang(m/s):%.3f,Acc_Ngang(m/s2):%.3f,Bias_Ngang:%.3f\n",
                              posE, velE, accelEast, biasE);
                break;

            case PLOT_COMBINED:
                // Hiển thị cả 2 trục Ngang & Dọc song song
                Serial.printf("Pos_Doc(m):%.3f,Vel_Doc(m/s):%.3f,Pos_Ngang(m):%.3f,Vel_Ngang(m/s):%.3f\n",
                              posN, velN, posE, velE);
                break;

            case PLOT_GPS_VS_KF:
                // So sánh GPS thô vs Kalman lọc mượt
                Serial.printf("GPS_Doc:%.2f,Kalman_Doc:%.2f,GPS_Ngang:%.2f,Kalman_Ngang:%.2f\n",
                              gpsN, posN, gpsE, posE);
                break;

            default:
                break;
        }
    }
}

// -----------------------------------------------------------------------------
// CHẾ ĐỘ 5: MÔ PHỎNG KIỂM CHỨNG TOÁN HỌC (SIMULATION SINE WAVE DEMO)
// -----------------------------------------------------------------------------
// Tự tạo quỹ đạo di chuyển hình sin mượt mà với nhiễu giả lập để người dùng
// kiểm tra thuật toán Kalman 2D v1.5 ngay trên bàn mà không cần di chuyển drone.
void runSimulationDemo() {
    uint32_t nowMicros = micros();
    float dt = (nowMicros - lastLoopMicros) * 1e-6f;
    if (dt <= 0.0f || dt > 0.02f) dt = 0.002f; // 500Hz
    lastLoopMicros = nowMicros;

    float t = (millis() - simStartMillis) / 1000.0f; // Thời gian mô phỏng (giây)

    // Quỹ đạo chuẩn lý thuyết (Ground Truth):
    // Trục Dọc di chuyển biên độ 2.0 mét chu kỳ 8 giây (tần số góc w = 2*PI/8)
    const float w = 2.0f * PI / 8.0f;
    float truePosN = 2.0f * sinf(w * t);
    float trueVelN = 2.0f * w * cosf(w * t);
    float trueAccN = -2.0f * w * w * sinf(w * t);

    // Trục Ngang di chuyển biên độ 1.2 mét lệch pha 90 độ (quỹ đạo elip)
    float truePosE = 1.2f * cosf(w * t);
    float trueVelE = -1.2f * w * sinf(w * t);
    float trueAccE = -1.2f * w * w * cosf(w * t);

    // Giả lập IMU có sai số:
    // - Nhiễu trắng ngẫu nhiên: ±0.2 m/s²
    // - Độ trôi tĩnh Bias gia tốc: +0.12 m/s² (giống như IMU bị lệch góc ~0.7 độ)
    float imuNoiseN = ((rand() % 100) / 100.0f - 0.5f) * 0.4f;
    float simAccN = trueAccN + 0.12f + imuNoiseN;

    float imuNoiseE = ((rand() % 100) / 100.0f - 0.5f) * 0.4f;
    float simAccE = trueAccE - 0.08f + imuNoiseE;

    // 1. Predict Kalman v1.5 ở 500Hz
    kalmanNorth.predict(simAccN, dt);
    kalmanEast.predict(simAccE, dt);

    // 2. Cập nhật GPS giả lập ở 10Hz (mỗi 100ms)
    //    GPS có nhiễu vị trí ±0.8m và nhiễu vận tốc ±0.15m/s
    if (millis() - lastSimGpsUpdateMs >= 100) {
        lastSimGpsUpdateMs = millis();

        float gpsNoisePosN = ((rand() % 100) / 100.0f - 0.5f) * 1.6f;
        float gpsNoiseVelN = ((rand() % 100) / 100.0f - 0.5f) * 0.3f;
        simSimulatedGPS_N = truePosN + gpsNoisePosN;
        float simGpsVelN  = trueVelN + gpsNoiseVelN;

        float gpsNoisePosE = ((rand() % 100) / 100.0f - 0.5f) * 1.6f;
        float gpsNoiseVelE = ((rand() % 100) / 100.0f - 0.5f) * 0.3f;
        simSimulatedGPS_E = truePosE + gpsNoisePosE;
        float simGpsVelE  = trueVelE + gpsNoiseVelE;

        kalmanNorth.update(simSimulatedGPS_N, simGpsVelN);
        kalmanEast.update(simSimulatedGPS_E, simGpsVelE);
    }

    // 3. Xuất đồ thị so sánh ra Serial Plotter (25Hz)
    if (millis() - lastPlotMillis >= 40) {
        lastPlotMillis = millis();

        // Hiển thị đồ thị chứng minh:
        // - GPS_N_Tho   : Tín hiệu GPS giật cục và nhiễu
        // - Kalman_Doc  : Tín hiệu Kalman v1.5 mượt mà bám sát
        // - V_Doc       : Vận tốc ước lượng
        // - Bias_Doc    : Thuật toán tự học và bù bias +0.12 m/s²
        Serial.printf("GPS_N_Tho:%.2f,Kalman_Doc:%.2f,V_Doc:%.2f,Bias_Doc:%.3f\n",
                      simSimulatedGPS_N,
                      kalmanNorth.getPosition(),
                      kalmanNorth.getVelocity(),
                      kalmanNorth.getBias());
    }
}

// -----------------------------------------------------------------------------
// VÒNG LẶP CHÍNH (LOOP)
// -----------------------------------------------------------------------------
void loop() {
    // 1. Nhận phím điều khiển từ bàn phím Serial
    if (Serial.available() > 0) {
        char cmd = Serial.read();
        while (Serial.available()) Serial.read(); // Xả sạch bộ đệm

        if (cmd == '0') {
            currentPlotMode = PLOT_ALL;
            Serial.println("\n[CHUYEN CHE DO] => [0] DO THI TOAN DIEN CHO APP MONITOR");
        } else if (cmd == '1') {
            currentPlotMode = PLOT_NORTH_AXIS;
            Serial.println("\n[CHUYEN CHE DO] => [1] DO THI TRUC DOC (North / Tien - Lui)");
        } else if (cmd == '2') {
            currentPlotMode = PLOT_EAST_AXIS;
            Serial.println("\n[CHUYEN CHE DO] => [2] DO THI TRUC NGANG (East / Trai - Phai)");
        } else if (cmd == '3') {
            currentPlotMode = PLOT_COMBINED;
            Serial.println("\n[CHUYEN CHE DO] => [3] DO THI HOP NHAT 2 TRUC (Ngang & Doc)");
        } else if (cmd == '4') {
            currentPlotMode = PLOT_GPS_VS_KF;
            Serial.println("\n[CHUYEN CHE DO] => [4] DO THI SO SANH GPS THO vs KALMAN");
        } else if (cmd == '5') {
            currentPlotMode = PLOT_SIMULATION;
            kalmanNorth.reset();
            kalmanEast.reset();
            simStartMillis = millis();
            Serial.println("\n[CHUYEN CHE DO] => [5] CHE DO MO PHONG TOAN HOC (Auto Sine Motion)");
        } else if (cmd == 'r' || cmd == 'R') {
            // Chốt lại mốc Home GPS tại tọa độ hiện tại nếu đã có Fix
            if (gps.getFixType() >= 2) {
                homeLat = gps.getLatitude();
                homeLon = gps.getLongitude();
                cosHomeLat = cos(homeLat * (PI / 180.0));
                homeFixed = true;
                Serial.printf("\n[RESET HOME] Da chot Home GPS moi: Lat=%.7f, Lon=%.7f\n", homeLat, homeLon);
            }
            // Reset mốc vị trí hiện tại về 0
            kalmanNorth.reset();
            kalmanEast.reset();
            Serial.println("[RESET] Da reset vi tri ve goc (0, 0)!");
        } else if (cmd == 'g' || cmd == 'G') {
            // Giả lập bơm 1 gói GPS tại mốc 0 (dành cho khi test trong phòng)
            kalmanNorth.update(0.0f, 0.0f);
            kalmanEast.update(0.0f, 0.0f);
            Serial.println("\n[GPS MAN] Da bom 1 moc GPS (0m, 0m/s) vao Kalman!");
        } else if (cmd == 'a' || cmd == 'A') {
            Serial.println("\n[CALIB ACCEL] Dang calib Level mat phang (Xin giu drone phang tren ban trong 3 giay)...");
            imu.calibrateAccel(3000);
            float bx, by, bz;
            imu.getAccelBias(bx, by, bz);
            Serial.printf("[OK] Bias Accel moi: X=%.4f, Y=%.4f, Z=%.4f (g)\n", bx, by, bz);
            // Reset LPF và Kalman
            ax_lpf = 0.0f; ay_lpf = 0.0f; az_lpf = 1.0f;
            kalmanNorth.reset();
            kalmanEast.reset();
            Serial.println("[CALIB ACCEL] Hoan tat calib Level thiet bi!");
        } else if (cmd == 'c' || cmd == 'C') {
            Serial.println("\n[CALIB GYRO] Dang calib Gyro tinh trong 2 giay (Xin giu yen drone)...");
            imu.calibrateGyro(2000);
            float gx, gy, gz;
            imu.getGyroBias(gx, gy, gz);
            Serial.printf("[OK] Bias Gyro moi: X=%.4f, Y=%.4f, Z=%.4f (deg/s)\n", gx, gy, gz);
            kalmanNorth.reset();
            kalmanEast.reset();
            Serial.println("[CALIB GYRO] Hoan tat calib Gyro!");
        } else if (cmd == 'b' || cmd == 'B') {
            Serial.println("\n[CALIB TOAN DIEN] BAT DAU HIEU CHUAN TOAN DIEN (5 giay):");
            Serial.println("  -> Buoc 1/2: Calib Gyro tinh trong 2 giay (Giu yen drone)...");
            imu.calibrateGyro(2000);
            float gx, gy, gz;
            imu.getGyroBias(gx, gy, gz);
            Serial.printf("  [OK] Bias Gyro: X=%.4f, Y=%.4f, Z=%.4f (deg/s)\n", gx, gy, gz);

            Serial.println("  -> Buoc 2/2: Calib Accel Level trong 3 giay (Dat phang drone)...");
            imu.calibrateAccel(3000);
            float bx, by, bz;
            imu.getAccelBias(bx, by, bz);
            Serial.printf("  [OK] Bias Accel: X=%.4f, Y=%.4f, Z=%.4f (g)\n", bx, by, bz);

            ax_lpf = 0.0f; ay_lpf = 0.0f; az_lpf = 1.0f;
            kalmanNorth.reset();
            kalmanEast.reset();
            Serial.println("[CALIB TOAN DIEN] Hoan tat thanh cong ca Gyro va Accel Level!");
        } else if (cmd == 'm' || cmd == 'M') {
            printHelpMenu();
        }
    }

    // 2. Chạy chế độ tương ứng
    if (currentPlotMode == PLOT_SIMULATION) {
        runSimulationDemo();
    } else {
        runRealtimeSensorEstimation();
    }
}
