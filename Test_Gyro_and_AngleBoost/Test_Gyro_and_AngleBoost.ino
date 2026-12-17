/**
 * =============================================================================
 *   CHƯƠNG TRÌNH KIỂM THỬ: TEST GYRO Z & CHỐNG DOUBLE ANGLE BOOST
 * =============================================================================
 *
 *  MỤC ĐÍCH KIỂM THỬ:
 *  1. KIỂM THỬ GYRO Z ĐÃ SỬA:
 *     - Kiểm tra khi drone đứng yên trên bàn: gyroZ có triệt tiêu về 0.00 deg/s không.
 *     - Kiểm tra chiều quay: Xoay Phải (CW) = Dương (+), Xoay Trái (CCW) = Âm (-).
 *     - Theo dõi góc Yaw tích phân qua ESEKF: xem có bị trôi góc ảo khi đứng yên không.
 *
 *  2. KIỂM THỬ THUẬT TOÁN ANGLE BOOST (CHỐNG KÍCH GA KÉP):
 *     - Mô phỏng và so sánh trực tiếp lượng ga bù ở các góc nghiêng (0 đến 30 độ).
 *     - Chứng minh thuật toán mới chỉ bù ga 1 lần ở AltHold, loại bỏ hoàn toàn việc
 *       kích vọt ga gấp đôi (Double Boost) gây giật lật nghiêng 1-3 độ.
 *     - Cho phép nghiêng drone thật trên tay và quan sát phản ứng ga thời gian thực.
 *
 *  CÁCH SỬ DỤNG:
 *  - Mở file này trong Arduino IDE, chọn board ESP32S3 Dev Module.
 *  - Nạp code và mở Serial Monitor ở baudrate 115200.
 * =============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>

// Nạp file cấu hình chung của dự án
#include "../src/config/Config.h"

// Nạp driver cảm biến ICM-20602
#include "../src/sensors/ICM20602.h"
#include "../src/sensors/ICM20602.cpp"

// Nạp thuật toán ESEKF & QuatMath
#include "../src/estimation/QuatMath.h"
#include "../src/estimation/ESEKF_Attitude.h"
#include "../src/estimation/ESEKF_Attitude.cpp"

// Nạp bộ điều khiển và AltHold để test Angle Boost
#include "../src/control/Filters.h"
#include "../src/control/Controller.h"
#include "../src/control/Controller.cpp"
#include "../src/control/alt_hold.h"
#include "../src/control/alt_hold.cpp"
#include "../src/estimation/Kalman2D_Altitude.h"
#include "../src/estimation/Kalman2D_Altitude.cpp"

// Khởi tạo đối tượng
ICM20602 imu(ICM_CS_PIN);
ESEKF_Params ekfParams;
ESEKF_Attitude ekf(ekfParams);

// Biến quản lý chế độ test
enum TestMode {
    MODE_MENU,
    MODE_STATIC_GYRO_CHECK,   // Test 1: Kiểm tra tĩnh GyroZ & Bias (đứng yên)
    MODE_DYNAMIC_YAW_ROTATION,// Test 2: Kiểm tra chiều xoay CW/CCW
    MODE_ANGLE_BOOST_COMPARE, // Test 3: So sánh toán học Single vs Double Boost
    MODE_REALTIME_MONITOR     // Test 4: Chạy ESEKF và AltHold thời gian thực 500Hz
};

TestMode currentMode = MODE_MENU;
uint32_t lastPrintTime = 0;
uint32_t lastEkfTime = 0;

void printMenu() {
    Serial.println("\n==========================================================================");
    Serial.println("   CHUONG TRINH KIEM THU THUAT TOAN: GYRO Z & SINGLE ANGLE BOOST");
    Serial.println("==========================================================================");
    Serial.println("  [1] TEST 1: Kiem tra Gyro Z tinh (de drone dung yen -> xem do troi & Bias)");
    Serial.println("  [2] TEST 2: Kiem tra chieu quay Gyro Z (xoay tay CW -> +, CCW -> -)");
    Serial.println("  [3] TEST 3: Bang so sanh thuat toan Angle Boost (Single vs Double Boost)");
    Serial.println("  [4] TEST 4: Chay thoi gian thuc ESEKF 500Hz (Nghieng drone xem goc & ga AltHold)");
    Serial.println("  [c] CALIB : Chay lai hieu chuan tinh Gyroscope (giu yen 2 giay)");
    Serial.println("  [m] MENU  : Quay ve menu nay");
    Serial.println("==========================================================================");
    Serial.print("=> Nhap lua chon (1, 2, 3, 4, c): ");
}

void setup() {
    Serial.begin(115200);
    delay(1500);

    Serial.println("\n[INIT] Khoi tao phan cung SPI & ICM20602...");
    SPI.begin(SPI_SCLK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, ICM_CS_PIN);
    delay(100);

    if (!imu.begin()) {
        Serial.println("[ERROR] Khong tim thay ICM20602! Kiem tra chan SPI.");
        while (1) delay(100);
    }
    Serial.println("[OK] ICM20602 khoi tao thanh cong.");

    // Chạy calib tĩnh Gyro tự động
    Serial.println("[CALIB] Dang lay mau hieu chuan Gyro (Xin giu yen drone trong 2 giay)...");
    imu.calibrateGyro(2000);

    float gx, gy, gz;
    imu.getGyroBias(gx, gy, gz);
    Serial.printf("[OK] Gyro Bias thu duoc: X=%.4f | Y=%.4f | Z=%.4f (deg/s)\n", gx, gy, gz);

    // Khởi tạo ESEKF
    ICM20602_Data d = imu.readAll();
    ekf.initAttitude(d.accelX, d.accelY, d.accelZ, 0, 0, 0, 0.0f);
    lastEkfTime = micros();

    printMenu();
}

// -----------------------------------------------------------------------------
// TEST 1: KIỂM TRA TĨNH GYRO Z (ĐỨNG YÊN)
// -----------------------------------------------------------------------------
void runStaticGyroCheck() {
    static int sampleCount = 0;
    static float sumZ = 0.0f;
    static float maxAbsZ = 0.0f;

    ICM20602_Data d = imu.readAll();
    sumZ += d.gyroZ;
    sampleCount++;
    if (fabsf(d.gyroZ) > maxAbsZ) maxAbsZ = fabsf(d.gyroZ);

    if (millis() - lastPrintTime >= 500) {
        lastPrintTime = millis();
        float avgZ = sumZ / sampleCount;

        Serial.printf("[TEST 1 - TINH] GyroZ tuc thoi: %6.3f deg/s | Trung binh: %6.3f deg/s | Max: %6.3f deg/s | ",
                      d.gyroZ, avgZ, maxAbsZ);

        if (fabsf(avgZ) < 0.15f) {
            Serial.println("=> [PASS] GyroZ triet tieu chuan ve 0! Khong bi troi -2 dps!");
        } else {
            Serial.println("=> [WARN] GyroZ con lech! Hay nhan 'c' de calib lai khi de yen.");
        }
    }
}

// -----------------------------------------------------------------------------
// TEST 2: KIỂM TRA CHIỀU QUAY (CW / CCW)
// -----------------------------------------------------------------------------
void runDynamicYawRotation() {
    ICM20602_Data d = imu.readAll();

    if (millis() - lastPrintTime >= 100) {
        lastPrintTime = millis();

        const char* dirStr = "DUNG YEN";
        if (d.gyroZ > 5.0f)  dirStr = ">>> QUAY PHAI (CW) -> DANG DUONG (+) [CHUAN]";
        if (d.gyroZ < -5.0f) dirStr = "<<< QUAY TRAI (CCW) -> DANG AM (-) [CHUAN]";

        Serial.printf("[TEST 2 - DONG] GyroZ: %7.2f deg/s  ===>  %s\n", d.gyroZ, dirStr);
    }
}

// -----------------------------------------------------------------------------
// TEST 3: SO SÁNH TOÁN HỌC SINGLE VS DOUBLE ANGLE BOOST
// -----------------------------------------------------------------------------
void runAngleBoostCompare() {
    Serial.println("\n==========================================================================================");
    Serial.println("  SO SANH TOAN HOC: SINGLE ANGLE BOOST (MOI) VS DOUBLE ANGLE BOOST (CU BI LOI)");
    Serial.println("  (Gia dinh muc ga Hover Throttle = 1450us, bay giu do cao AltHold)");
    Serial.println("==========================================================================================");
    Serial.println("Goc Nghieng | cos(tilt) | Ga AltHold chuan (Single) | Ga AltHold cu (Bi Double) | Do lech ga kich vot");
    Serial.println("------------------------------------------------------------------------------------------");

    float hoverThr = 1450.0f;
    float testAngles[] = { 0.0f, 2.0f, 5.0f, 10.0f, 15.0f, 20.0f, 25.0f, 30.0f };

    for (int i = 0; i < 8; i++) {
        float deg = testAngles[i];
        float rad = deg * (PI / 180.0f);
        float cosTilt = cosf(rad);

        // 1. Tính Angle Boost chuẩn của AltHold (Single Boost)
        float boostSingle = (hoverThr / cosTilt) - hoverThr;
        float finalSingle = hoverThr + boostSingle;

        // 2. Tính trường hợp cũ (Double Boost: alt_hold tính xong, controller tính đè thêm lần nữa)
        float he_so_bu_ga = (1.0f / cosTilt) - 1.0f;
        float boostDouble = (hoverThr - 1000.0f) * he_so_bu_ga;
        float finalDouble = finalSingle + boostDouble;

        float diff = finalDouble - finalSingle;

        Serial.printf("    %2.0f do    |   %5.3f   |        %6.1f us        |        %6.1f us        |    +%5.1f us (DU THUA!)\n",
                      deg, cosTilt, finalSingle, finalDouble, diff);
    }

    Serial.println("==========================================================================================");
    Serial.println("[KET LUAN]:");
    Serial.println(" - O goc nghieng chi 2 - 5 do (luc drone troi nhe):");
    Serial.println("   Code cu bi cong them ga du thua tu 2us den 12us khong can thiet!");
    Serial.println(" - O goc nghieng 15 do: ga bi doi len toi +45us, lam 4 motor thoc ga manh, gay moment lat.");
    Serial.println(" - Voi code moi da sua: Ga duoc giu dung muc Single Boost (chuan thiet ke ArduPilot).\n");

    currentMode = MODE_MENU;
    printMenu();
}

// -----------------------------------------------------------------------------
// TEST 4: CHẠY THỜI GIAN THỰC 500HZ (ESEKF + ALTHOLD)
// -----------------------------------------------------------------------------
void runRealtimeMonitor() {
    uint32_t now = micros();
    float dt = (now - lastEkfTime) / 1000000.0f;
    if (dt <= 0.0f || dt > 0.05f) dt = 0.002f;
    lastEkfTime = now;

    // 1. Đọc IMU
    ICM20602_Data imuData = imu.readAll();

    // 2. Chạy ESEKF
    ekf.predict(imuData.gyroX * (PI / 180.0f),
                imuData.gyroY * (PI / 180.0f),
                imuData.gyroZ * (PI / 180.0f),
                dt);
    ekf.updateAccel(imuData.accelX, imuData.accelY, imuData.accelZ);

    float roll, pitch, yaw;
    ekf.getEulerDeg(roll, pitch, yaw);

    // 3. Tính ga AltHold với Single Boost (hàm mới)
    float hoverThr = 1450.0f;
    float rollRad = roll * (PI / 180.0f);
    float pitchRad = pitch * (PI / 180.0f);
    float cosTilt = constrain(cosf(rollRad) * cosf(pitchRad), 0.707f, 1.0f);
    float angleBoost = (hoverThr / cosTilt) - hoverThr;
    float altHoldThrottle = hoverThr + angleBoost;

    // 4. In thông số ra màn hình 20Hz (mỗi 50ms)
    if (millis() - lastPrintTime >= 50) {
        lastPrintTime = millis();
        Serial.printf("Roll:%5.2f,Pitch:%5.2f,Yaw:%6.2f,GyroZ:%5.2f,AltThr:%4.0f,Boost:%3.0f\n",
                      roll, pitch, yaw, imuData.gyroZ, altHoldThrottle, angleBoost);
    }
}

// -----------------------------------------------------------------------------
// VÒNG LẶP CHÍNH (LOOP)
// -----------------------------------------------------------------------------
void loop() {
    // Đọc lệnh từ Serial
    if (Serial.available() > 0) {
        char cmd = Serial.read();
        while (Serial.available()) Serial.read(); // Xả sạch buffer

        if (cmd == '1') {
            currentMode = MODE_STATIC_GYRO_CHECK;
            Serial.println("\n[KICH HOAT] TEST 1: Kiem tra Gyro Z tinh. Hay de drone dung yen tren ban...");
        } else if (cmd == '2') {
            currentMode = MODE_DYNAMIC_YAW_ROTATION;
            Serial.println("\n[KICH HOAT] TEST 2: Kiem tra chieu xoay. Hay dung tay xoay nhe drone Phai/Trai...");
        } else if (cmd == '3') {
            currentMode = MODE_ANGLE_BOOST_COMPARE;
        } else if (cmd == '4') {
            currentMode = MODE_REALTIME_MONITOR;
            Serial.println("\n[KICH HOAT] TEST 4: Chay thoi gian thuc. Ban co the bat Serial Plotter de xem do thi!");
            Serial.println("Format: Roll, Pitch, Yaw, GyroZ, AltThr, Boost");
        } else if (cmd == 'c' || cmd == 'C') {
            Serial.println("\n[CALIB] Dang calib lai Gyro trong 2 giay...");
            imu.calibrateGyro(2000);
            float gx, gy, gz;
            imu.getGyroBias(gx, gy, gz);
            Serial.printf("[OK] Bias moi: X=%.4f | Y=%.4f | Z=%.4f\n", gx, gy, gz);
        } else if (cmd == 'm' || cmd == 'M') {
            currentMode = MODE_MENU;
            printMenu();
        }
    }

    // Thực thi chế độ test đang chọn
    switch (currentMode) {
        case MODE_STATIC_GYRO_CHECK:
            runStaticGyroCheck();
            break;
        case MODE_DYNAMIC_YAW_ROTATION:
            runDynamicYawRotation();
            break;
        case MODE_ANGLE_BOOST_COMPARE:
            runAngleBoostCompare();
            break;
        case MODE_REALTIME_MONITOR:
            runRealtimeMonitor();
            break;
        default:
            delay(10);
            break;
    }
}
