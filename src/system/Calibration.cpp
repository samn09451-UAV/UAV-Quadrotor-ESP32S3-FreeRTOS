#include "Calibration.h"
#include "../drivers/EspNowManager.h"
#include "../config/DebugUtils.h"

// =============================================================================
// begin() — Khởi động chuỗi calib tự động khi boot
// =============================================================================
void Calibration::begin(ICM20602 &imu, Preferences &prefs) {
    // 1. Calib Gyro tự động mỗi lần boot (nhạy cảm nhiệt độ → phải làm mỗi lần)
    loadGyroBias(imu, prefs);
    // 2. Nạp Accel Bias đã lưu từ Flash (ổn định theo nhiệt độ → lưu 1 lần)
    loadAccelBias(imu, prefs);
    // Dừng để người dùng kịp đọc log
    delay(2000);
}

// =============================================================================
// loadAccelBias() — Đọc Accel Bias từ Flash NVS, áp dụng vào IMU
// =============================================================================
void Calibration::loadAccelBias(ICM20602 &imu, Preferences &prefs) {
    prefs.begin("calib", false);
    if (prefs.isKey("ax")) {
        float ax = prefs.getFloat("ax");
        float ay = prefs.getFloat("ay");
        float az = prefs.getFloat("az");
        imu.setAccelBias(ax, ay, az);
        DEBUG_PRINTLN("[OK] Da nap Accel Bias tu Flash.");
    } else {
        DEBUG_PRINTLN("[!] CHUA CO ACCEL BIAS. Go chu 'c' vao Serial de Calib!");
    }
    prefs.end();
}

// =============================================================================
// runAccelCalib() — Hiệu chuẩn Gia tốc kế và lưu Flash
// =============================================================================
void Calibration::runAccelCalib(ICM20602 &imu, Preferences &prefs) {
    DEBUG_PRINTLN("\n=================================");
    DEBUG_PRINTLN("BAT DAU CALIB ACCEL TRONG 3 GIAY...");
    DEBUG_PRINTLN("HAY DAM BAO DRONE NAM NGANG VA KHONG CHAM VAO!");
    espNetwork.sendGCSMessage(1, "Calib Accel: Dat Drone yen tren mat phang!");
    delay(3000);

    DEBUG_PRINTLN("Dang lay mau (5000 mau)...");
    espNetwork.sendGCSMessage(0, "Calib Accel: Dang lay mau (5000 mau)...");
    imu.calibrateAccel(5000);

    float bx, by, bz;
    imu.getAccelBias(bx, by, bz);

    prefs.begin("calib", false);
    prefs.putFloat("ax", bx);
    prefs.putFloat("ay", by);
    prefs.putFloat("az", bz);
    prefs.end();

    DEBUG_PRINTLN("CALIB ACCEL THANH CONG! DA LUU VAO FLASH.");
    DEBUG_PRINTF("Bias X: %.4f | Y: %.4f | Z: %.4f\n", bx, by, bz);
    DEBUG_PRINTLN("=================================\n");
    espNetwork.sendGCSMessage(0, "AccelCalib:Offsets:%.4f,%.4f,%.4f", bx, by, bz);
    espNetwork.sendGCSMessage(0, "Calib Accel: THANH CONG (Da luu Flash)");
}

// =============================================================================
// loadGyroBias() — Tự động calib Gyro mỗi boot (nhạy nhiệt độ)
// =============================================================================
void Calibration::loadGyroBias(ICM20602 &imu, Preferences &prefs) {
    DEBUG_PRINTLN("[!] TU DONG HIEN CHUAN GYRO LUC BOOT (Hay giu yen Drone trong 3 giay)...");
    runGyroCalib(imu, prefs);
}

// =============================================================================
// runGyroCalib() — Hiệu chuẩn Con quay Gyroscope
// =============================================================================
void Calibration::runGyroCalib(ICM20602 &imu, Preferences &prefs) {
    DEBUG_PRINTLN("Dang Calib Gyro (Dung cham vao Drone)...");
    espNetwork.sendGCSMessage(0, "Calib Gyro: Dang thuc hien (3000 mau)...");
    imu.calibrateGyro(3000);

    float gx, gy, gz;
    imu.getGyroBias(gx, gy, gz);
    prefs.begin("calib", false);
    prefs.putFloat("gx", gx);
    prefs.putFloat("gy", gy);
    prefs.putFloat("gz", gz);
    prefs.end();

    DEBUG_PRINTLN("[OK] Calib Gyro hoan tat.");
    DEBUG_PRINTF("Gyro Bias X: %.4f | Y: %.4f | Z: %.4f\n", gx, gy, gz);
    espNetwork.sendGCSMessage(0, "Calib Gyro: Hoan tat.");
}

// =============================================================================
// =============================================================================
//  PHẦN LA BÀN — LEAST-SQUARES SPHERE FIT
// =============================================================================
// =============================================================================

// -----------------------------------------------------------------------------
// solveLeastSquares4x4() — Giải hệ phương trình tuyến tính 4×4
//
// Thuật toán: Gaussian Elimination với Partial Pivoting
//
// Input:
//   mat[4][5]  = Ma trận tăng cường [A|b], kích thước 4 hàng × 5 cột
//                Cột 0-3: ma trận hệ số A | Cột 4: vế phải b
//                ⚠ Hàm này SẼ THAY ĐỔI nội dung mat (in-place)
//
// Output:
//   result[4]  = Nghiệm [x0, x1, x2, x3]
//   return     = true nếu giải được, false nếu ma trận suy biến
// -----------------------------------------------------------------------------
static bool solveLeastSquares4x4(double mat[4][5], double result[4]) {

    // ── BƯỚC 1: Forward Elimination (Khử tiến) với Partial Pivoting (double 64-bit) ──
    for (int col = 0; col < 4; col++) {

        int    pivotRow = col;
        double maxVal   = fabs(mat[col][col]);
        for (int row = col + 1; row < 4; row++) {
            if (fabs(mat[row][col]) > maxVal) {
                maxVal   = fabs(mat[row][col]);
                pivotRow = row;
            }
        }

        if (pivotRow != col) {
            for (int j = 0; j <= 4; j++) {
                double tmp       = mat[col][j];
                mat[col][j]      = mat[pivotRow][j];
                mat[pivotRow][j] = tmp;
            }
        }

        if (fabs(mat[col][col]) < 1e-10) return false;

        for (int row = col + 1; row < 4; row++) {
            double factor = mat[row][col] / mat[col][col];
            for (int j = col; j <= 4; j++) {
                mat[row][j] -= factor * mat[col][j];
            }
        }
    }

    // ── BƯỚC 2: Back Substitution (Thế ngược) ────────────────────────────────
    for (int row = 3; row >= 0; row--) {
        result[row] = mat[row][4];
        for (int col = row + 1; col < 4; col++) {
            result[row] -= mat[row][col] * result[col];
        }
        result[row] /= mat[row][row];
    }

    return true;
}

// -----------------------------------------------------------------------------
// runCompassCalib() — Hiệu chuẩn la bàn bằng Least-Squares Sphere Fit
//
// NGUYÊN LÝ TOÁN HỌC:
// ┌─────────────────────────────────────────────────────────────────────────┐
// │ Khi xoay drone đều, điểm đo (xi,yi,zi) nằm trên ellipsoid lệch tâm.   │
// │                                                                         │
// │ Phương trình hình cầu lý tưởng:                                        │
// │   (x-cx)² + (y-cy)² + (z-cz)² = r²                                    │
// │                                                                         │
// │ Khai triển và đặt: A=-2cx, B=-2cy, C=-2cz, D=cx²+cy²+cz²-r²          │
// │   → fi = A·xi + B·yi + C·zi + D    (fi = xi²+yi²+zi²)                 │
// │   → Đây là hệ TUYẾN TÍNH N phương trình, 4 ẩn số [A,B,C,D]           │
// │                                                                         │
// │ Giải bằng Normal Equations: (MᵀM)·[A,B,C,D]ᵀ = Mᵀ·f                 │
// │   → Hệ 4×4 giải được bằng Gaussian Elimination                        │
// │                                                                         │
// │ Trích xuất kết quả:                                                    │
// │   cx = -A/2    (Hard-iron offset X)                                    │
// │   cy = -B/2    (Hard-iron offset Y)                                    │
// │   cz = -C/2    (Hard-iron offset Z)                                    │
// │   r  = √(cx²+cy²+cz²-D)    (Bán kính hình cầu)                       │
// └─────────────────────────────────────────────────────────────────────────┘
//
// ƯU ĐIỂM so với Min-Max cũ:
//   ✅ Dùng TẤT CẢ N điểm → ít bị outlier ảnh hưởng
//   ✅ Không cần lưu N điểm vào RAM (chỉ tích lũy 13 tổng double)
//   ✅ Tự bù lệch ngay cả khi xoay chưa hoàn hảo
//   ✅ Có validation đầy đủ trước khi lưu Flash
// -----------------------------------------------------------------------------
void Calibration::runCompassCalib(QMC5883P &compass, Preferences &prefs) {

    // ── Hướng dẫn người dùng ──
    espNetwork.sendGCSMessage(1, "Calib Mag (Sphere Fit): Xoay Drone 3 truc trong 30 giay!");
    espNetwork.sendGCSMessage(0,
        "Pha1: Nam ngang -> Yaw 360 | "
        "Pha2: Dung mui 90 -> Yaw 360 | "
        "Pha3: Nghieng canh 90 -> Yaw 360");
    delay(2000);

    // =========================================================================
    // PHẦN A: THU THẬP DỮ LIỆU — Incremental Accumulation (tiết kiệm RAM)
    //
    // Thay vì lưu N×3 float (hàng KB RAM), chỉ cần 13 biến double để tích lũy
    // tất cả thông tin cần thiết để xây dựng Normal Equations.
    // =========================================================================

    // ── Tổng cho ma trận MᵀM (4×4, đối xứng → chỉ cần 10 phần tử) ──
    double sum_x2 = 0.0, sum_y2 = 0.0, sum_z2 = 0.0; // Σ(xi²), Σ(yi²), Σ(zi²)
    double sum_xy = 0.0, sum_xz = 0.0, sum_yz = 0.0; // Σ(xi·yi), Σ(xi·zi), Σ(yi·zi)
    double sum_x  = 0.0, sum_y  = 0.0, sum_z  = 0.0; // Σ(xi), Σ(yi), Σ(zi)

    // ── Tổng cho vế phải Mᵀ·f (vector 4×1) ──
    // fi = xi²+yi²+zi² = vế phải của phương trình tuyến tính mỗi điểm
    double sum_xf = 0.0, sum_yf = 0.0, sum_zf = 0.0; // Σ(xi·fi), Σ(yi·fi), Σ(zi·fi)
    double sum_f  = 0.0;                               // Σ(fi)

    int N = 0; // Số mẫu đã thu thập

    // ── Min/Max theo từng trục để tính Soft-iron Scale sau ──
    // Lưu ý: (maxX - minX) KHÔNG đổi khi tịnh tiến tâm → dùng raw data là đúng
    float minX =  1e9f, maxX = -1e9f;
    float minY =  1e9f, maxY = -1e9f;
    float minZ =  1e9f, maxZ = -1e9f;

    // ── Vòng lặp thu thập 30 giây ──
    uint32_t startTime = millis();
    uint32_t lastPrint  = 0;

    while (millis() - startTime < 30000) {

        QMC5883P_RawData raw = compass.readRaw(); // Đọc dữ liệu thô 16-bit từ QMC5883P

        // Bỏ qua mẫu lỗi (I2C timeout → cảm biến trả về 0,0,0)
        if (raw.x == 0 && raw.y == 0 && raw.z == 0) {
            delay(20);
            continue;
        }

        // Tích lũy bằng double 64-bit để giữ nguyên độ chính xác khi Hard-iron offset lớn
        double xi = (double)raw.x;
        double yi = (double)raw.y;
        double zi = (double)raw.z;

        // fi = xi²+yi²+zi² = vế phải của phương trình hình cầu tuyến tính hóa
        double fi = xi*xi + yi*yi + zi*zi;

        // ── Tích lũy từng phần tử vào Normal Equations ──
        //
        // Cấu trúc ma trận MᵀM (dùng khi xây dựng mat[4][5]):
        //   [Σx²   Σxy   Σxz   Σx ]
        //   [Σxy   Σy²   Σyz   Σy ]
        //   [Σxz   Σyz   Σz²   Σz ]
        //   [Σx    Σy    Σz    N  ]
        sum_x2 += (double)(xi * xi); // [0][0] của MᵀM
        sum_y2 += (double)(yi * yi); // [1][1]
        sum_z2 += (double)(zi * zi); // [2][2]
        sum_xy += (double)(xi * yi); // [0][1] = [1][0] (đối xứng)
        sum_xz += (double)(xi * zi); // [0][2] = [2][0]
        sum_yz += (double)(yi * zi); // [1][2] = [2][1]
        sum_x  += (double)xi;        // [0][3] = [3][0] (cột/hàng cuối)
        sum_y  += (double)yi;        // [1][3] = [3][1]
        sum_z  += (double)zi;        // [2][3] = [3][2]

        // Vế phải Mᵀ·f:   [Σxf, Σyf, Σzf, Σf]ᵀ
        sum_xf += xi * fi; // phần tử [0]
        sum_yf += yi * fi; // phần tử [1]
        sum_zf += zi * fi; // phần tử [2]
        sum_f  += fi;      // phần tử [3]
        N++;

        // Theo dõi Min/Max (translation-invariant → tính từ raw data là đúng)
        float xf = (float)raw.x, yf = (float)raw.y, zf = (float)raw.z;
        if (xf < minX) minX = xf;  if (xf > maxX) maxX = xf;
        if (yf < minY) minY = yf;  if (yf > maxY) maxY = yf;
        if (zf < minZ) minZ = zf;  if (zf > maxZ) maxZ = zf;

        // In đếm ngược mỗi 1 giây
        if (millis() - lastPrint > 1000) {
            lastPrint = millis();
            int secsLeft = 30 - (int)((millis() - startTime) / 1000);
            espNetwork.sendGCSMessage(0,
                "Calib Mag: Con lai %d giay (da thu %d mau)...", secsLeft, N);
        }

        delay(20); // 50Hz → tối đa ~1500 mẫu trong 30 giây
    }

    // =========================================================================
    // PHẦN B: KIỂM TRA SỐ MẪU TỐI THIỂU
    // Cần ít nhất 30 mẫu để giải Normal Equations tin cậy
    // =========================================================================
    if (N < 30) {
        espNetwork.sendGCSMessage(2,
            "Calib Mag: THAT BAI! Chi co %d mau (can >= 30). "
            "Kiem tra ket noi I2C hoac thu lai!", N);
        return; // Không lưu Flash, giữ nguyên calib cũ
    }

    // =========================================================================
    // PHẦN C: XÂY DỰNG MA TRẬN TĂNG CƯỜNG [MᵀM | Mᵀf]
    //
    // Hệ Normal Equations đầy đủ:
    //
    //   [Σx²   Σxy   Σxz   Σx ] [A]   [Σxf]
    //   [Σxy   Σy²   Σyz   Σy ] [B] = [Σyf]
    //   [Σxz   Σyz   Σz²   Σz ] [C]   [Σzf]
    //   [Σx    Σy    Σz    N  ] [D]   [Σf ]
    //
    // mat[i][4] = cột b (vế phải), mat[i][0..3] = ma trận A
    // =========================================================================
    double mat[4][5] = {
        { sum_x2, sum_xy, sum_xz, sum_x,     sum_xf },
        { sum_xy, sum_y2, sum_yz, sum_y,     sum_yf },
        { sum_xz, sum_yz, sum_z2, sum_z,     sum_zf },
        { sum_x,  sum_y,  sum_z,  (double)N, sum_f  }
    };

    // =========================================================================
    // PHẦN D: GIẢI HỆ 4×4 BẰNG DOUBLE 64-BIT → TÌM [A, B, C, D]
    // =========================================================================
    double abcd[4] = { 0.0, 0.0, 0.0, 0.0 };

    if (!solveLeastSquares4x4(mat, abcd)) {
        espNetwork.sendGCSMessage(2,
            "Calib Mag: THAT BAI! Du lieu khong du 3D. "
            "Phai xoay DU: nam ngang, dung mui VA nghieng canh!");
        return;
    }

    double cx = abcd[0] * 0.5;
    double cy = abcd[1] * 0.5;
    double cz = abcd[2] * 0.5;
    double D  = abcd[3];

    float offsetX = (float)cx;
    float offsetY = (float)cy;
    float offsetZ = (float)cz;

    double radiusSqD = cx*cx + cy*cy + cz*cz + D;
    float radiusSq = (float)radiusSqD;
    if (radiusSqD <= 0.0) {
        espNetwork.sendGCSMessage(2,
            "Calib Mag: THAT BAI! Ban kinh am (r2=%.1f). "
            "Nhieu qua lon hoac cam bien bi loi. Thu lai!", radiusSq);
        return;
    }
    float radius = (float)sqrt(radiusSqD); // Bán kính thực (LSB)

    // =========================================================================
    // PHẦN F: TÍNH SOFT-IRON SCALE
    //
    // Sau khi có Hard-iron offset, Soft-iron hiệu chỉnh độ méo hình học.
    // Phương pháp: chuẩn hóa 3 bán trục ellipsoid về bằng nhau (= hình cầu).
    //
    //   deltaX = (maxX - minX) / 2   →  bán trục đo được theo X (LSB)
    //   avgDelta = (dX + dY + dZ) / 3  →  bán kính trung bình mục tiêu
    //   scaleX = avgDelta / deltaX   →  hệ số scale để kéo về hình cầu
    //
    // Tại sao dùng raw min/max (không dùng centered)?
    //   (maxX - minX) là bất biến tịnh tiến → kết quả delta đúng dù chưa trừ cx
    // =========================================================================
    float deltaX = (maxX - minX) / 2.0f; // Bán trục ellipsoid theo X (LSB)
    float deltaY = (maxY - minY) / 2.0f; // Bán trục ellipsoid theo Y (LSB)
    float deltaZ = (maxZ - minZ) / 2.0f; // Bán trục ellipsoid theo Z (LSB)

    // =========================================================================
    // PHẦN G: VALIDATION — Kiểm tra chất lượng TRƯỚC KHI LƯU Flash
    //
    // Nguyên tắc: Nếu calib xấu → KHÔNG lưu (giữ calib cũ)
    //             Tốt hơn không calib hơn là lưu calib sai vào Flash
    // =========================================================================

    // G1: Delta mỗi trục > 200 LSB → xoay đủ góc mỗi chiều
    //     @ ±12G, 2000 LSB/G: 200 LSB ≈ 0.1 Gauss → ngưỡng tối thiểu hợp lý
    bool deltaOk = (deltaX > 200.0f) && (deltaY > 200.0f) && (deltaZ > 200.0f);
    if (!deltaOk) {
        espNetwork.sendGCSMessage(2,
            "Calib Mag: THAT BAI! "
            "Delta X=%.0f Y=%.0f Z=%.0f LSB (can > 200 LSB). "
            "Phai xoay DUNG MUI va NGHIENG CANH them!",
            deltaX, deltaY, deltaZ);
        return;
    }

    // G2: Scale mỗi trục trong khoảng [0.5, 2.0]
    //     Scale càng gần 1.0 → ellipsoid càng tròn → calib tốt
    //     Scale < 0.5 hoặc > 2.0 → méo quá nhiều → dữ liệu không tin cậy
    float avgDelta = (deltaX + deltaY + deltaZ) / 3.0f;
    float scaleX   = avgDelta / deltaX; // Scale trục X để chuẩn hóa về hình cầu
    float scaleY   = avgDelta / deltaY; // Scale trục Y
    float scaleZ   = avgDelta / deltaZ; // Scale trục Z

    bool scaleOk = (scaleX > 0.5f && scaleX < 2.0f) &&
                   (scaleY > 0.5f && scaleY < 2.0f) &&
                   (scaleZ > 0.5f && scaleZ < 2.0f);
    if (!scaleOk) {
        espNetwork.sendGCSMessage(2,
            "Calib Mag: THAT BAI! "
            "Scale X=%.3f Y=%.3f Z=%.3f (can 0.5~2.0). "
            "Xoay lai va dam bao xa nguon nhieu (motor, cap dien)!",
            scaleX, scaleY, scaleZ);
        return;
    }

    // G3: Bán kính phải trong dải hợp lệ
    //     @ ±12G, 2000 LSB/G: từ trường Trái Đất ≈ 0.3–0.6 G → 600–1200 LSB
    //     Đặt ngưỡng rộng (50–5000) để tương thích nhiều địa điểm địa lý
    if (radius < 50.0f || radius > 5000.0f) {
        espNetwork.sendGCSMessage(2,
            "Calib Mag: THAT BAI! Ban kinh r=%.1f LSB (can 50~5000 LSB). "
            "Cam bien bi nhieu qua lon hoac hu hong?", radius);
        return;
    }

    // =========================================================================
    // PHẦN H: LƯU VÀO FLASH NVS VÀ ÁP DỤNG NGAY
    // Chỉ chạy khi TẤT CẢ validation đều PASS
    // =========================================================================
    prefs.begin("calib", false); // Mở Flash ở chế độ đọc/ghi
    prefs.putFloat("mx_off", offsetX); // Lưu Hard-iron offset X vào Flash
    prefs.putFloat("my_off", offsetY); // Lưu Hard-iron offset Y
    prefs.putFloat("mz_off", offsetZ); // Lưu Hard-iron offset Z
    prefs.putFloat("mx_scl", scaleX);  // Lưu Soft-iron scale X
    prefs.putFloat("my_scl", scaleY);  // Lưu Soft-iron scale Y
    prefs.putFloat("mz_scl", scaleZ);  // Lưu Soft-iron scale Z
    prefs.end();

    // Áp dụng ngay vào object compass (không cần reboot)
    compass.setCalibration(offsetX, offsetY, offsetZ, scaleX, scaleY, scaleZ);

    // Gửi kết quả đầy đủ về GCS
    espNetwork.sendGCSMessage(0,
        "MagCalib:Offsets:%.2f,%.2f,%.2f", offsetX, offsetY, offsetZ);
    espNetwork.sendGCSMessage(0,
        "MagCalib:Scales:%.4f,%.4f,%.4f", scaleX, scaleY, scaleZ);
    espNetwork.sendGCSMessage(0,
        "MagCalib:Info: r=%.1f LSB | N=%d mau | dX=%.0f dY=%.0f dZ=%.0f",
        radius, N, deltaX, deltaY, deltaZ);
    espNetwork.sendGCSMessage(0,
        "Calib Mag: THANH CONG! Da luu Flash va ap dung ngay.");
}

// =============================================================================
// loadCompassCalib() — Nạp thông số calib la bàn từ Flash khi boot
//
// Gọi hàm này 1 lần trong setup() sau khi compass.begin() thành công.
// Logic tập trung tại đây, không rải rác trong .ino
// =============================================================================
void Calibration::loadCompassCalib(QMC5883P &compass, Preferences &prefs) {
    prefs.begin("calib", true); // Mở Flash ở chế độ CHỈ ĐỌC (an toàn)

    if (prefs.isKey("mx_off")) {
        // Có dữ liệu calib la bàn trong Flash → nạp vào compass object
        float mx_off = prefs.getFloat("mx_off", 0.0f);
        float my_off = prefs.getFloat("my_off", 0.0f);
        float mz_off = prefs.getFloat("mz_off", 0.0f);
        float mx_scl = prefs.getFloat("mx_scl", 1.0f);
        float my_scl = prefs.getFloat("my_scl", 1.0f);
        float mz_scl = prefs.getFloat("mz_scl", 1.0f);
        prefs.end();

        // Áp dụng vào object compass → từ đây readCalibrated() dùng giá trị này
        compass.setCalibration(mx_off, my_off, mz_off, mx_scl, my_scl, mz_scl);

        DEBUG_PRINTLN("[OK] Da nap Compass Calib (Sphere Fit) tu Flash.");
        DEBUG_PRINTF("  Offset: X=%.2f  Y=%.2f  Z=%.2f LSB\n", mx_off, my_off, mz_off);
        DEBUG_PRINTF("  Scale:  X=%.4f  Y=%.4f  Z=%.4f\n",     mx_scl, my_scl, mz_scl);
    } else {
        prefs.end();
        // Chưa có calib → compass dùng offset=0, scale=1 (dữ liệu thô)
        DEBUG_PRINTLN("[!] CHUA CO COMPASS CALIB trong Flash!");
        DEBUG_PRINTLN("    -> Vao GCS -> 'Calib La Ban' truoc khi bay thuc te.");
    }
}