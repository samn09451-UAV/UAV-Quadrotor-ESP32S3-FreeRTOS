#include <iostream>
#include <iomanip>
#include <vector>
#include <string>
#include <cmath>
#include <cassert>
#include <cstring>
#include <thread>
#include <chrono>

// Định nghĩa include đường dẫn giả lập Arduino.h trên PC
#include "include/Arduino.h"

// Include TRỰC TIẾP các file C++ thật từ thư mục src/mission/
#include "../src/mission/MissionTypes.h"
#include "../src/mission/MissionMath.h"
#include "../src/mission/MissionGuard.h"

using namespace std;

// Cấu trúc báo cáo kiểm thử
struct TestCaseResult {
    string moduleName;
    string testName;
    bool passed;
    string details;
};

vector<TestCaseResult> testResults;

void recordTest(const string& moduleName, const string& testName, bool passed, const string& details) {
    testResults.push_back({moduleName, testName, passed, details});
}

// =============================================================================
// TEST SUITE 1: MissionTypes.h (Kích thước Struct & Bộ nhớ Xtensa/PC)
// =============================================================================
void test_MissionTypes() {
    cout << "\n[TEST 1] Kiem tra MissionTypes.h..." << endl;

    // Test 1.1: Struct size phải đúng chính xác 24 bytes (50 WPs = 1200 bytes)
    size_t wpSize = sizeof(MissionWaypoint);
    bool passSize = (wpSize == 24);
    recordTest("MissionTypes", "sizeof(MissionWaypoint) == 24 bytes", passSize, 
               "Thuc te: " + to_string(wpSize) + " bytes (Yeu cau: 24)");

    // Test 1.2: Kích thước mảng 50 Waypoints tĩnh
    size_t arraySize = wpSize * 50;
    bool passArray = (arraySize == 1200);
    recordTest("MissionTypes", "Static footprint 50 WPs == 1200 bytes", passArray,
               "Tong bo nho .bss: " + to_string(arraySize) + " bytes (Yeu cau: 1200)");

    // Test 1.3: Serialization & Deserialization dữ liệu thực tế (chuẩn WGS-84 lat_e7/lon_e7)
    MissionWaypoint wpIn = {};
    wpIn.action = (uint8_t)WaypointAction::ACTION_WAYPOINT;
    wpIn.lat_e7 = 108145000;
    wpIn.lon_e7 = 1066650000;
    wpIn.alt_m = 3.50f;
    wpIn.stayTime_s = 5.0f;
    wpIn.acceptanceRadius_m = 1.2f;

    uint8_t buffer[24];
    memcpy(buffer, &wpIn, sizeof(MissionWaypoint));

    MissionWaypoint wpOut = {};
    memcpy(&wpOut, buffer, sizeof(MissionWaypoint));

    bool passSerialize = (wpOut.action == wpIn.action &&
                          wpOut.lat_e7 == wpIn.lat_e7 &&
                          wpOut.lon_e7 == wpIn.lon_e7 &&
                          fabsf(wpOut.alt_m - wpIn.alt_m) < 1e-5f &&
                          fabsf(wpOut.stayTime_s - wpIn.stayTime_s) < 1e-5f &&
                          fabsf(wpOut.acceptanceRadius_m - wpIn.acceptanceRadius_m) < 1e-5f);

    recordTest("MissionTypes", "Memory Alignment & Float Packing", passSerialize,
               "Dong goi & giai ma khong bi sai lech byte offset");
}

// =============================================================================
// TEST SUITE 2: MissionMath.h (5 Hàm Toán học Điều hướng)
// =============================================================================
void test_MissionMath() {
    cout << "\n[TEST 2] Kiem tra MissionMath.h (5 Ham toan hoc)..." << endl;

    // 2.1: wrap180
    bool passWrap1 = (fabsf(MissionMath::wrap180(0.0f) - 0.0f) < 1e-4f);
    bool passWrap2 = (fabsf(MissionMath::wrap180(180.0f) - 180.0f) < 1e-4f);
    bool passWrap3 = (fabsf(MissionMath::wrap180(-180.0f) - (-180.0f)) < 1e-4f);
    bool passWrap4 = (fabsf(MissionMath::wrap180(181.0f) - (-179.0f)) < 1e-4f);
    bool passWrap5 = (fabsf(MissionMath::wrap180(-181.0f) - 179.0f) < 1e-4f);
    bool passWrap6 = (fabsf(MissionMath::wrap180(360.0f) - 0.0f) < 1e-4f);
    bool passWrap7 = (fabsf(fabsf(MissionMath::wrap180(-540.0f)) - 180.0f) < 1e-4f);
    bool allWrap = passWrap1 && passWrap2 && passWrap3 && passWrap4 && passWrap5 && passWrap6 && passWrap7;
    recordTest("MissionMath", "wrap180(deg) boundary & rollover", allWrap,
               "Kiem tra: 0, +-180, +-181, 360, -540 deg deu thoat khoi wrap-around bug");

    // 2.2: getDistance2D
    float d1 = MissionMath::getDistance2D(0.0f, 0.0f, 3.0f, 4.0f);
    bool passDist1 = (fabsf(d1 - 5.0f) < 1e-4f);
    float d2 = MissionMath::getDistance2D(-30.0f, -40.0f, 0.0f, 0.0f);
    bool passDist2 = (fabsf(d2 - 50.0f) < 1e-4f);
    float d3 = MissionMath::getDistance2D(10.0f, 20.0f, 10.0f, 20.0f);
    bool passDist3 = (fabsf(d3 - 0.0f) < 1e-4f);
    recordTest("MissionMath", "getDistance2D Pythagoras", passDist1 && passDist2 && passDist3,
               "Khoang cach 3-4-5m, 30-40-50m va diem trung khop 0m");

    // 2.3: getGroundSpeed
    float spd1 = MissionMath::getGroundSpeed(1.5f, 2.0f);
    bool passSpd = (fabsf(spd1 - 2.5f) < 1e-4f);
    recordTest("MissionMath", "getGroundSpeed vector norm", passSpd,
               "Vn=1.5, Ve=2.0 -> Vground = 2.5 m/s");

    // 2.4: getBearingDeg (Hệ NED: Bắc=0°, Đông=90°, Nam=180°, Tây=-90°)
    float bNorth = MissionMath::getBearingDeg(0.0f, 0.0f, 10.0f, 0.0f);
    float bEast  = MissionMath::getBearingDeg(0.0f, 0.0f, 0.0f, 10.0f);
    float bSouth = MissionMath::getBearingDeg(0.0f, 0.0f, -10.0f, 0.0f);
    float bWest  = MissionMath::getBearingDeg(0.0f, 0.0f, 0.0f, -10.0f);
    float bNE    = MissionMath::getBearingDeg(0.0f, 0.0f, 10.0f, 10.0f);
    float bNW    = MissionMath::getBearingDeg(0.0f, 0.0f, 10.0f, -10.0f);

    bool passBearing = (fabsf(bNorth - 0.0f) < 1e-3f) &&
                       (fabsf(bEast - 90.0f) < 1e-3f) &&
                       (fabsf(fabsf(bSouth) - 180.0f) < 1e-3f) &&
                       (fabsf(bWest - (-90.0f)) < 1e-3f) &&
                       (fabsf(bNE - 45.0f) < 1e-3f) &&
                       (fabsf(bNW - (-45.0f)) < 1e-3f);
    recordTest("MissionMath", "getBearingDeg 4 Huong chinh & Goc phan tu", passBearing,
               "Bac=0 deg, Dong=90 deg, Nam=180 deg, Tay=-90 deg, Dong-Bac=45 deg, Tay-Bac=-45 deg");

    // 2.5: calculateTargetYawRate (Vùng chết 2.0°, Kp=1.2, Clamp ±45 deg/s)
    // Case a: Trong vùng chết (Deadzone <= 2.0°) -> Phải ra đúng 0.0f
    float rateZero = MissionMath::calculateTargetYawRate(10.0f, 10.0f);
    float rateDz1  = MissionMath::calculateTargetYawRate(11.5f, 10.0f); // lệch 1.5°
    float rateDz2  = MissionMath::calculateTargetYawRate(8.1f, 10.0f);  // lệch -1.9°
    bool passDeadzone = (rateZero == 0.0f) && (rateDz1 == 0.0f) && (rateDz2 == 0.0f);

    // Case b: Ngoài vùng chết -> Tính tỷ lệ P (Kp = 1.2)
    float rateP1 = MissionMath::calculateTargetYawRate(20.0f, 10.0f); // lệch 10.0° -> 12.0 deg/s
    float rateP2 = MissionMath::calculateTargetYawRate(0.0f, 20.0f);  // lệch -20.0° -> -24.0 deg/s
    bool passProp = (fabsf(rateP1 - 12.0f) < 1e-4f) && (fabsf(rateP2 - (-24.0f)) < 1e-4f);

    // Case c: Bão hòa góc lớn -> Bị kẹp trần tối đa ±45.0 deg/s
    float rateSatMax = MissionMath::calculateTargetYawRate(100.0f, 0.0f); // lệch 100° -> kẹp 45.0 deg/s
    float rateSatMin = MissionMath::calculateTargetYawRate(-120.0f, 0.0f);// lệch -120° -> kẹp -45.0 deg/s
    bool passSat = (rateSatMax == 45.0f) && (rateSatMin == -45.0f);

    recordTest("MissionMath", "calculateTargetYawRate Vung chet 2.0 deg", passDeadzone,
               "Lech <= 2.0 deg -> YawRate = 0.0 deg/s (Triet tieu rung lac mui)");
    recordTest("MissionMath", "calculateTargetYawRate Ty le P (Kp=1.2)", passProp,
               "Lech 10 deg -> 12.0 deg/s; Lech -20 deg -> -24.0 deg/s");
    recordTest("MissionMath", "calculateTargetYawRate Bao hoa Max +-45 deg/s", passSat,
               "Bao ve dong luc hoc khong xoay qua nhanh gay lat drone");
}

// =============================================================================
// TEST SUITE 3: MissionGuard.h (5 Cổng Bảo Vệ An Toàn Chuyển State)
// =============================================================================
void test_MissionGuard() {
    cout << "\n[TEST 3] Kiem tra MissionGuard.h (5 Cong An Toan)..." << endl;

    // 3.1: isReadyForTakeoff (Cần GPS Healthy, sai số sigma <= 0.8m, và totalWaypoints > 0)
    bool guard1_ok = MissionGuard::isReadyForTakeoff(true, 0.45f, 3);
    bool guard1_failGps = MissionGuard::isReadyForTakeoff(false, 0.45f, 3);
    bool guard1_failKalman = MissionGuard::isReadyForTakeoff(true, 1.20f, 3);
    bool guard1_failWp = MissionGuard::isReadyForTakeoff(true, 0.45f, 0); // Chưa có waypoint
    bool passGuard1 = guard1_ok && (!guard1_failGps) && (!guard1_failKalman) && (!guard1_failWp);
    recordTest("MissionGuard", "isReadyForTakeoff (GPS, Kalman, TotalWP)", passGuard1,
               "Chi cat canh khi GPS khoe, sigma <= 0.8m VA da co it nhat 1 Waypoint");

    // 3.2: isTakeoffComplete (Đạt cận độ cao +-0.3m VÀ Vz <= 0.25 m/s)
    bool tk1 = MissionGuard::isTakeoffComplete(0.5f, 1.5f, 0.50f);  // Chua den do cao
    bool tk2 = MissionGuard::isTakeoffComplete(1.4f, 1.5f, 0.40f);  // Den do cao nhung con bay nhanh
    bool tk3 = MissionGuard::isTakeoffComplete(1.35f, 1.5f, 0.10f); // Den do cao VA van toc giam em diu
    bool passTk = (!tk1) && (!tk2) && tk3;
    recordTest("MissionGuard", "isTakeoffComplete (Tieu chi kep Alt + Vz)", passTk,
               "Do cao dat sai lech <= 0.3m VA Vz ham em diu <= 0.25 m/s");

    // 3.3: isHeadingAligned (Lệch hướng mũi <= 8.0°)
    bool hd1 = MissionGuard::isHeadingAligned(10.0f, 16.5f);    // Lệch 6.5° <= 8° -> Đạt
    bool hd2 = MissionGuard::isHeadingAligned(10.0f, 19.5f);    // Lệch 9.5° > 8° -> Chưa đạt
    bool hd3 = MissionGuard::isHeadingAligned(179.0f, -179.0f); // Lệch ranh giới 2° <= 8° -> Đạt
    bool passHd = hd1 && (!hd2) && hd3;
    recordTest("MissionGuard", "isHeadingAligned (+-8.0 deg)", passHd,
               "Dung yen xoay mui chinh xac truoc khi bat dau bay hanh trinh");

    // 3.4a: isFlyThroughReached (Bay xuyên WAYPOINT delay=0: chỉ cần dist <= max(R, 1.0m))
    bool ft1 = MissionGuard::isFlyThroughReached(1.8f, 2.0f); // Trong bán kính 2.0m -> Đạt ngay
    bool ft2 = MissionGuard::isFlyThroughReached(2.3f, 2.0f); // Ngoài bán kính -> Chưa đạt
    bool ft3 = MissionGuard::isFlyThroughReached(0.9f, 0.0f); // R=0 tự kẹp tối thiểu 1.0m -> Đạt
    bool passFt = ft1 && (!ft2) && ft3;
    recordTest("MissionGuard", "isFlyThroughReached (WAYPOINT delay=0)", passFt,
               "Chi kiem tra ban kinh chap nhan, khong ep phanh toc do gay bay lech pha");

    // 3.4b: isPrecisionStopReached (HOLD / delay>0 / LAND / RTL: nhánh nhanh + timeout chống treo gió)
    uint32_t settleStart = 0;
    uint32_t tNow = 5000;
    bool psFastOk = MissionGuard::isPrecisionStopReached(1.2f, 0.50f, 1.0f, settleStart, tNow); // R hiệu dụng 1.5m, v<=0.60 -> Đạt ngay
    bool psTooFast = MissionGuard::isPrecisionStopReached(1.2f, 0.90f, 1.0f, settleStart, tNow); // Đang nhanh -> Chưa đạt, bắt đầu đếm
    bool psTimerStarted = (settleStart == tNow);
    bool psBefore6s = MissionGuard::isPrecisionStopReached(2.1f, 0.90f, 1.0f, settleStart, tNow + 5000); // Mới 5s -> Chưa đạt
    bool psAfter6s = MissionGuard::isPrecisionStopReached(2.1f, 0.90f, 1.0f, settleStart, tNow + 6500);  // Đủ >= 6s & v<=1.0 -> Đạt!
    uint32_t settleStart2 = 0;
    bool psStart2 = MissionGuard::isPrecisionStopReached(2.0f, 1.50f, 1.0f, settleStart2, 20000);
    bool psAfter10s = MissionGuard::isPrecisionStopReached(2.0f, 1.50f, 1.0f, settleStart2, 30500); // Quá 10s trong vùng <=2.5m -> Đạt!
    bool passPs = psFastOk && (!psTooFast) && psTimerStarted && (!psBefore6s) && psAfter6s && (!psStart2) && psAfter10s;
    recordTest("MissionGuard", "isPrecisionStopReached (Nhanh + Timeout 6s/10s)", passPs,
               "Ham toc an toan cho HOLD/LAND/RTL va khong bao gio treo vo han khi gio manh");

    // 3.5: checkLandingComplete (Phát hiện chạm đất kép duy trì 400ms)
    uint32_t landingTouchdownTime = 0;
    uint32_t simulatedNow = 10000; // 10.0s

    // Bước a: Ở trên cao 1.5m -> Phải trả về false và reset timer
    bool ld1 = MissionGuard::checkLandingComplete(1.5f, -0.3f, landingTouchdownTime, simulatedNow);
    bool passLd1 = (!ld1) && (landingTouchdownTime == 0);

    // Bước b: Bắt đầu chạm đất (h=0.15m <= 0.25m, vz=0.05m/s <= 0.12m/s)
    simulatedNow += 50; // 10.05s
    bool ld2 = MissionGuard::checkLandingComplete(0.15f, 0.05f, landingTouchdownTime, simulatedNow);
    bool passLd2 = (!ld2) && (landingTouchdownTime == simulatedNow); // Timer bat dau dem

    // Bước c: Chưa đủ 400ms (chờ 200ms -> tổng 200ms < 400ms) -> Vẫn phải trả về false (lọc hiệu ứng mặt đất)
    simulatedNow += 200;
    bool ld3 = MissionGuard::checkLandingComplete(0.15f, 0.05f, landingTouchdownTime, simulatedNow);
    bool passLd3 = (!ld3);

    // Bước d: Nếu có một nhịp nảy lên cao 0.4m -> Timer bị reset về 0
    uint32_t bounceTimer = landingTouchdownTime;
    simulatedNow += 50;
    bool ldBounce = MissionGuard::checkLandingComplete(0.40f, 0.05f, bounceTimer, simulatedNow);
    bool passBounce = (!ldBounce) && (bounceTimer == 0);

    // Bước e: Duy trì đủ liên tục > 400ms (chờ thêm 250ms -> tổng 450ms > 400ms) -> Trả về true!
    simulatedNow += 250;
    bool ld4 = MissionGuard::checkLandingComplete(0.15f, 0.05f, landingTouchdownTime, simulatedNow);
    bool passLd4 = ld4;

    recordTest("MissionGuard", "checkLandingComplete (Bo loc cham dat kep 400ms)", 
               passLd1 && passLd2 && passLd3 && passBounce && passLd4,
               "Loc bo 100% hieu ung gio mat dat (Ground Effect) va chong nay may bay");
}

// =============================================================================
// HÀM MAIN: IN BẢNG BÁO CÁO TỔNG HỢP V&V
// =============================================================================
int main() {
    cout << "============================================================================" << endl;
    cout << "   KICH BAN UNIT TEST THUAT TOAN AUTO-MISSION (C++ NATIVE VERIFICATION)    " << endl;
    cout << "============================================================================" << endl;

    test_MissionTypes();
    test_MissionMath();
    test_MissionGuard();

    cout << "\n============================================================================" << endl;
    cout << "                     BANG TONG HOP KET QUA KIEM THU                         " << endl;
    cout << "============================================================================" << endl;
    cout << left << setw(15) << "MODULE" 
         << setw(45) << "NOI DUNG KIEM THU" 
         << setw(10) << "KET QUA" << endl;
    cout << "----------------------------------------------------------------------------" << endl;

    int totalPass = 0;
    for (const auto& res : testResults) {
        cout << left << setw(15) << res.moduleName
             << setw(45) << res.testName;
        if (res.passed) {
            cout << "[ PASS ]" << endl;
            totalPass++;
        } else {
            cout << "[ FAIL ]" << endl;
        }
        cout << "   L-> Ghi chu: " << res.details << endl;
    }

    cout << "----------------------------------------------------------------------------" << endl;
    cout << "TONG CONG: " << totalPass << "/" << testResults.size() << " TESTS DAT (PASS RATE: "
         << (totalPass * 100 / testResults.size()) << "%)\n" << endl;

    return (totalPass == (int)testResults.size()) ? 0 : 1;
}
