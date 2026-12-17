#ifndef QUAT_MATH_H
#define QUAT_MATH_H

/**
 * @file  QuatMath.h
 * @brief Thư viện toán Quaternion tinh gọn cho ESEKF_Attitude.
 *
 * Tất cả hàm đều là `inline`, không cấp phát bộ nhớ động, chạy thẳng trên
 * FPU phần cứng của ESP32-S3.
 *
 * =============================================================================
 *  QUY ƯỚC & ĐƠN VỊ  (đọc trước khi dùng bất kỳ hàm nào bên dưới)
 * =============================================================================
 *
 *  1. Quaternion (chuẩn Hamilton, giống ArduPilot NavEKF3)
 *  -------------------------------------------------------------------------
 *   Biến | Ý nghĩa                         | Đơn vị          | Ghi chú
 *   -----+---------------------------------+-----------------+---------------
 *   q[0] | q0 - phần thực (scalar)         | không thứ nguyên| Nằm phẳng: 1
 *   q[1] | q1 - phần ảo theo trục X        | không thứ nguyên| Nằm phẳng: 0
 *   q[2] | q2 - phần ảo theo trục Y        | không thứ nguyên| Nằm phẳng: 0
 *   q[3] | q3 - phần ảo theo trục Z        | không thứ nguyên| Nằm phẳng: 0
 *
 *   Drone nằm phẳng, mũi hướng Bắc  ->  q = [1, 0, 0, 0]
 *   Quaternion hợp lệ luôn có độ dài bằng 1 (xem quatNormalize).
 *
 *  2. Hệ trục tọa độ NED (North - East - Down)
 *  -------------------------------------------------------------------------
 *   X = Bắc (hướng mũi drone)    Y = Đông (cánh phải)    Z = Xuống (trọng lực)
 *
 *  3. Chiều xoay giữa hai hệ tọa độ (R(q) là ma trận xoay sinh ra từ q)
 *  -------------------------------------------------------------------------
 *   body -> NED :  v_ned  = R(q)  * v_body   ->  rotateBodyVectorToNED()
 *   NED  -> body:  v_body = R(q)^T * v_ned   ->  rotateNEDVectorToBody()
 *
 *  4. Đơn vị góc
 *  -------------------------------------------------------------------------
 *   Hậu tố _rad = radian, _deg = độ, _radps = radian/giây, _dps = độ/giây.
 *   Hai hàm đổi Euler <-> quaternion dùng thứ tự xoay ZYX (Yaw-Pitch-Roll).
 *
 *  5. Thuật ngữ "boxplus" (ký hiệu toán học: q ⊞ dθ)
 *  -------------------------------------------------------------------------
 *   Là phép "cộng sai số góc nhỏ vào quaternion" bằng PHÉP NHÂN quaternion:
 *       q_mới = q_cũ ⊗ quat(dθ)
 *   KHÔNG phải cộng đại số từng phần tử. Dùng ở bước Inject trong ESKF
 *   (xem quatBoxPlus).
 * =============================================================================
 */

#include <math.h>

#ifndef QM_PI
  #define QM_PI         3.14159265358979f
#endif
#define QM_DEG2RAD      (QM_PI / 180.0f)   // Đổi Độ -> Radian
#define QM_RAD2DEG      (180.0f / QM_PI)   // Đổi Radian -> Độ
#define QM_NORM_EPS     1e-7f              // Ngưỡng bảo vệ chia cho 0

// =============================================================================
// HÀM 1: quatNormalize
// =============================================================================
/**
 * @brief Chuẩn hóa quaternion về độ dài đơn vị (|q| = 1), ghi đè tại chỗ.
 *
 * Nếu độ dài quá nhỏ (< QM_NORM_EPS) thì quaternion đã hỏng, hàm đặt lại về
 * quaternion đơn vị [1, 0, 0, 0] (drone nằm phẳng) thay vì chia cho 0.
 *
 * @param[in,out] q  Quaternion [q0, q1, q2, q3], được ghi đè bằng kết quả.
 */
inline void quatNormalize(float q[4]) {
    float norm = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (norm < QM_NORM_EPS) {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
        return;
    }
    float inv = 1.0f / norm;
    q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
}

// =============================================================================
// HÀM 2: quatMultiply
// =============================================================================
/**
 * @brief Tích Hamilton của hai quaternion: out = p ⊗ q.
 *
 * Thứ tự quan trọng: p ⊗ q khác q ⊗ p. Ý nghĩa: xoay theo q trước,
 * rồi xoay theo p (tùy quy ước khung tham chiếu).
 * An toàn khi `out` trùng địa chỉ với `p` hoặc `q` (kết quả tính xong mới ghi).
 *
 * @param[in]  p    Quaternion thứ nhất [p0, p1, p2, p3].
 * @param[in]  q    Quaternion thứ hai  [q0, q1, q2, q3].
 * @param[out] out  Kết quả p ⊗ q. Không tự chuẩn hóa.
 */
inline void quatMultiply(const float p[4], const float q[4], float out[4]) {
    float r0 = p[0]*q[0] - p[1]*q[1] - p[2]*q[2] - p[3]*q[3];
    float r1 = p[0]*q[1] + p[1]*q[0] + p[2]*q[3] - p[3]*q[2];
    float r2 = p[0]*q[2] - p[1]*q[3] + p[2]*q[0] + p[3]*q[1];
    float r3 = p[0]*q[3] + p[1]*q[2] - p[2]*q[1] + p[3]*q[0];
    out[0] = r0; out[1] = r1; out[2] = r2; out[3] = r3;
}

// =============================================================================
// HÀM 3: quatToEuler
// =============================================================================
/**
 * @brief Đổi quaternion sang góc Euler (độ), thứ tự ZYX.
 *
 * Khoảng giá trị đầu ra: roll và yaw trong (-180, 180], pitch trong [-90, 90].
 * Giá trị đưa vào asinf được kẹp trong [-1, 1] để không sinh NaN khi pitch
 * sát ±90 độ (gimbal lock).
 *
 * @param[in]  q          Quaternion đơn vị [q0, q1, q2, q3].
 * @param[out] roll_deg   Góc lăn, xoay quanh trục X (độ).
 * @param[out] pitch_deg  Góc chúi, xoay quanh trục Y (độ).
 * @param[out] yaw_deg    Góc hướng, xoay quanh trục Z (độ).
 */
inline void quatToEuler(const float q[4], float& roll_deg, float& pitch_deg, float& yaw_deg) {
    // Roll (xoay quanh trục X)
    float sinr_cosp = 2.0f * (q[0]*q[1] + q[2]*q[3]);
    float cosr_cosp = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]);
    roll_deg = atan2f(sinr_cosp, cosr_cosp) * QM_RAD2DEG;

    // Pitch (xoay quanh trục Y)
    float sinp = 2.0f * (q[0]*q[2] - q[3]*q[1]);
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    pitch_deg = asinf(sinp) * QM_RAD2DEG;

    // Yaw (xoay quanh trục Z)
    float siny_cosp = 2.0f * (q[0]*q[3] + q[1]*q[2]);
    float cosy_cosp = 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]);
    yaw_deg = atan2f(siny_cosp, cosy_cosp) * QM_RAD2DEG;
}

// =============================================================================
// HÀM 4: quatExpMap  (tên cũ: exp_quat)
// =============================================================================
/**
 * @brief Đổi vector quay (rotation vector) sang quaternion xoay vi sai.
 *
 * Vector quay có HƯỚNG = trục quay, ĐỘ DÀI = góc quay (rad).
 * Dùng để tích phân gyro: rotVec_rad = gyro(rad/s) * dt(s).
 * Khi góc < 1e-8 rad dùng xấp xỉ bậc nhất để tránh chia cho 0 ở sin(θ/2)/θ.
 *
 * @param[in]  rotVec_rad  Vector quay [x, y, z] (rad).
 * @param[out] dq          Quaternion xoay tương ứng, đã chuẩn hóa.
 */
inline void quatExpMap(const float rotVec_rad[3], float dq[4]) {
    float angle = sqrtf(rotVec_rad[0]*rotVec_rad[0]
                      + rotVec_rad[1]*rotVec_rad[1]
                      + rotVec_rad[2]*rotVec_rad[2]);

    if (angle < 1e-8f) {
        dq[0] = 1.0f;
        dq[1] = 0.5f * rotVec_rad[0];
        dq[2] = 0.5f * rotVec_rad[1];
        dq[3] = 0.5f * rotVec_rad[2];
    } else {
        float half_angle = angle * 0.5f;
        float s = sinf(half_angle) / angle;
        dq[0] = cosf(half_angle);
        dq[1] = s * rotVec_rad[0];
        dq[2] = s * rotVec_rad[1];
        dq[3] = s * rotVec_rad[2];
    }
    quatNormalize(dq);
}

// =============================================================================
// HÀM 5: quatBoxPlus  (tên cũ: boxplus)
// =============================================================================
/**
 * @brief Toán tử ⊞: bù sai số góc nhỏ vào quaternion danh định (bước Inject).
 *
 * Công thức: q_nominal <- normalize( q_nominal ⊗ [1, dθ/2] ).
 * Dùng xấp xỉ bậc nhất cho quaternion sai số vì dθ sau mỗi lần cập nhật luôn
 * rất nhỏ (xem Solà, "Quaternion kinematics for the error-state KF").
 *
 * @param[in,out] q_nominal        Quaternion danh định, ghi đè bằng kết quả.
 * @param[in]     deltaTheta_rad   Sai số góc [x, y, z] trong khung body (rad).
 */
inline void quatBoxPlus(float q_nominal[4], const float deltaTheta_rad[3]) {
    float dq[4] = {
        1.0f,
        0.5f * deltaTheta_rad[0],
        0.5f * deltaTheta_rad[1],
        0.5f * deltaTheta_rad[2]
    };

    float q_new[4];
    quatMultiply(q_nominal, dq, q_new);

    q_nominal[0] = q_new[0];
    q_nominal[1] = q_new[1];
    q_nominal[2] = q_new[2];
    q_nominal[3] = q_new[3];
    quatNormalize(q_nominal);
}

// =============================================================================
// HÀM 6: eulerToQuat
// =============================================================================
/**
 * @brief Đổi góc Euler (rad) sang quaternion, thứ tự ZYX.
 *
 * @param[in]  roll_rad   Góc lăn quanh trục X (rad).
 * @param[in]  pitch_rad  Góc chúi quanh trục Y (rad).
 * @param[in]  yaw_rad    Góc hướng quanh trục Z (rad).
 * @param[out] q          Quaternion kết quả, đã chuẩn hóa.
 */
inline void eulerToQuat(float roll_rad, float pitch_rad, float yaw_rad, float q[4]) {
    float c_roll  = cosf(roll_rad  * 0.5f);
    float s_roll  = sinf(roll_rad  * 0.5f);
    float c_pitch = cosf(pitch_rad * 0.5f);
    float s_pitch = sinf(pitch_rad * 0.5f);
    float c_yaw   = cosf(yaw_rad   * 0.5f);
    float s_yaw   = sinf(yaw_rad   * 0.5f);

    q[0] = c_yaw * c_pitch * c_roll + s_yaw * s_pitch * s_roll;
    q[1] = c_yaw * c_pitch * s_roll - s_yaw * s_pitch * c_roll;
    q[2] = c_yaw * s_pitch * c_roll + s_yaw * c_pitch * s_roll;
    q[3] = s_yaw * c_pitch * c_roll - c_yaw * s_pitch * s_roll;

    quatNormalize(q);
}

// =============================================================================
// HÀM 7: quatConjugate
// =============================================================================
/**
 * @brief Quaternion liên hợp (đảo dấu phần ảo). Với quaternion đơn vị,
 *        liên hợp chính là nghịch đảo: phép xoay ngược lại.
 *
 * @param[in]  q    Quaternion đơn vị [q0, q1, q2, q3].
 * @param[out] out  Kết quả [q0, -q1, -q2, -q3]. Được phép trùng địa chỉ với q.
 */
inline void quatConjugate(const float q[4], float out[4]) {
    out[0] =  q[0];
    out[1] = -q[1];
    out[2] = -q[2];
    out[3] = -q[3];
}

// =============================================================================
// HÀM 8: gravityInBodyFrame
// =============================================================================
/**
 * @brief Hướng trọng lực trong khung body: h(q), vector ĐƠN VỊ (không phải m/s²).
 *
 * Liên hệ chéo: kết quả tương đương gọi
 *     rotateNEDVectorToBody(q, 0, 0, 1, ...)
 * Chỉ khác là các số hạng nhân với 0 đã được lược bỏ để chạy nhanh hơn.
 * Khi nằm phẳng (q = [1,0,0,0]) kết quả là [0, 0, 1].
 * Đây là "giá trị dự đoán" mà bộ lọc so sánh với vector gia tốc kế đã chuẩn hóa.
 *
 * @param[in]  q                Quaternion đơn vị [q0, q1, q2, q3].
 * @param[out] gravityDir_body  Vector đơn vị hướng trọng lực [x, y, z].
 */
inline void gravityInBodyFrame(const float q[4], float gravityDir_body[3]) {
    gravityDir_body[0] = 2.0f * (q[1]*q[3] - q[0]*q[2]);
    gravityDir_body[1] = 2.0f * (q[2]*q[3] + q[0]*q[1]);
    gravityDir_body[2] = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]);
}

// =============================================================================
// HÀM 9: rotateBodyVectorToNED
// =============================================================================
/**
 * @brief Xoay vector từ khung Body sang khung Earth NED: v_ned = R(q) * v_body.
 *
 * Thay thế hoàn toàn 6 lời gọi sin/cos Euler trong FlightTasks.cpp.
 *
 * @param[in]  q      Quaternion đơn vị [q0, q1, q2, q3].
 * @param[in]  bx     Thành phần X của vector trong khung body.
 * @param[in]  by     Thành phần Y của vector trong khung body.
 * @param[in]  bz     Thành phần Z của vector trong khung body.
 * @param[out] ned_x  Thành phần Bắc của vector trong khung NED.
 * @param[out] ned_y  Thành phần Đông của vector trong khung NED.
 * @param[out] ned_z  Thành phần Xuống của vector trong khung NED.
 */
inline void rotateBodyVectorToNED(const float q[4],
                                   float bx, float by, float bz,
                                   float &ned_x, float &ned_y, float &ned_z)
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];

    ned_x = (1.0f - 2.0f*(q2*q2 + q3*q3)) * bx
          + 2.0f*(q1*q2 - q0*q3)           * by
          + 2.0f*(q1*q3 + q0*q2)           * bz;

    ned_y = 2.0f*(q1*q2 + q0*q3)           * bx
          + (1.0f - 2.0f*(q1*q1 + q3*q3)) * by
          + 2.0f*(q2*q3 - q0*q1)           * bz;

    ned_z = 2.0f*(q1*q3 - q0*q2)           * bx
          + 2.0f*(q2*q3 + q0*q1)           * by
          + (1.0f - 2.0f*(q1*q1 + q2*q2)) * bz;
}

// =============================================================================
// HÀM 10: rotateNEDVectorToBody
// =============================================================================
/**
 * @brief Xoay vector từ khung Earth NED sang khung Body: v_body = R(q)^T * v_ned.
 *
 * Là phép ngược của rotateBodyVectorToNED (ma trận chuyển vị).
 *
 * @param[in]  q       Quaternion đơn vị [q0, q1, q2, q3].
 * @param[in]  nx      Thành phần Bắc của vector trong khung NED.
 * @param[in]  ny      Thành phần Đông của vector trong khung NED.
 * @param[in]  nz      Thành phần Xuống của vector trong khung NED.
 * @param[out] body_x  Thành phần X của vector trong khung body.
 * @param[out] body_y  Thành phần Y của vector trong khung body.
 * @param[out] body_z  Thành phần Z của vector trong khung body.
 */
inline void rotateNEDVectorToBody(const float q[4],
                                   float nx, float ny, float nz,
                                   float &body_x, float &body_y, float &body_z)
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];

    body_x = (1.0f - 2.0f*(q2*q2 + q3*q3)) * nx
           + 2.0f*(q1*q2 + q0*q3)           * ny
           + 2.0f*(q1*q3 - q0*q2)           * nz;

    body_y = 2.0f*(q1*q2 - q0*q3)           * nx
           + (1.0f - 2.0f*(q1*q1 + q3*q3)) * ny
           + 2.0f*(q2*q3 + q0*q1)           * nz;

    body_z = 2.0f*(q1*q3 + q0*q2)           * nx
           + 2.0f*(q2*q3 - q0*q1)           * ny
           + (1.0f - 2.0f*(q1*q1 + q2*q2)) * nz;
}

#endif // QUAT_MATH_H
