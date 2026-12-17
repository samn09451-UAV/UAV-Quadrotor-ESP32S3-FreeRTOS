#include "Kalman2D_Position.h"
#include <math.h>

// =============================================================================
//  Constructor: khởi tạo với tham số nhiễu mặc định
// =============================================================================
Kalman2D_Position::Kalman2D_Position(float q_accel, float r_gpsPos,
                                     float r_gpsVel)
    : _p(0.0f), _v(0.0f), _b(0.0f), _P00(10.0f), _P01(0.0f), _P02(0.0f),
      _P11(1.0f), _P12(0.0f), _P22(0.1f), _Q(q_accel), _Rpos(r_gpsPos),
      _Rvel(r_gpsVel), _gatePos(5.0f), _consecutiveGateFail(0), _jumpAccum(0.0f) {}

// =============================================================================
//  reset() — Gọi khi GPS fix lần đầu, drone chuẩn bị bay
// =============================================================================
void Kalman2D_Position::reset() {
  _p = 0.0f;
  _v = 0.0f;
  _b = 0.0f;

  // Khởi tạo P với độ không chắc lớn — P sẽ hội tụ sau vài giây
  _P00 = 10.0f;
  _P01 = 0.0f;
  _P02 = 0.0f;
  _P11 = 1.0f;
  _P12 = 0.0f;
  _P22 = 0.1f;

  _consecutiveGateFail = 0;
  _jumpAccum = 0.0f;
}

// =============================================================================
//  predict() — Gọi 500Hz mỗi khi có dữ liệu IMU mới
//
//  Mô hình động học (State Transition):
//    p_new = p + v*dt + 0.5*(a - b)*dt²    ← vị trí = tích phân vận tốc
//    v_new = v + (a - b)*dt                 ← vận tốc = tích phân gia tốc hiệu
//    chỉnh b_new = b                              ← bias được giữ nguyên
//    (random walk)
//
//  Ma trận F (Jacobian của hệ động học):
//        [ 1  dt  -dt²/2 ]
//    F = [ 0   1    -dt  ]
//        [ 0   0      1  ]
//
//  Ma trận Q (Process Noise) — theo mô hình nhiễu gia tốc trắng cường độ _Q:
//    Qpp = _Q * dt³/3    Qpv = _Q * dt²/2    Qpb = 0
//    Qvp = _Q * dt²/2    Qvv = _Q * dt       Qvb = 0
//    Qbp = 0             Qbv = 0             Qbb = _Q_bias * dt
//  (Nguồn: Bar-Shalom "Estimation with Applications to Tracking and
//  Navigation", Ch.6)
// =============================================================================
void Kalman2D_Position::predict(float accel, float dt) {
  const float dt2 = dt * dt;
  const float dt3 = dt2 * dt;

  // --- Bước 1: Tính gia tốc thực (đã bù bias ước lượng) ---
  float a_eff = accel - _b; // gia tốc hiệu dụng (m/s²)

  // --- Bước 2: Dự báo vector trạng thái mới ---
  // p_new = p + v*dt + 0.5*a_eff*dt²
  _p = _p + _v * dt + 0.5f * a_eff * dt2;
  // v_new = v + a_eff*dt
  _v = _v + a_eff * dt;
  // b_new = b (bias được mô hình hóa là random walk, Kalman sẽ từ từ cập nhật
  // qua GPS) _b = _b;   ← không cần viết, giữ nguyên

  // --- Bước 3: Lan truyền ma trận P theo công thức P_new = F*P*F^T + Q ---
  //
  //  F = [ 1  dt  -dt²/2 ]    (mô hình: p tích phân v, v tích phân (a-b))
  //      [ 0   1    -dt  ]
  //      [ 0   0      1  ]
  //
  //  Công thức: P_new[i,j] = sum_k sum_l F[i,k] * P[k,l] * F[j,l]  +  Q[i,j]
  //  Vì F đặc biệt (thưa), ta nhân từng bước:
  //    Bước A: FP = F * P (nhân hàng F với P)
  //    Bước B: FPFt = FP * F^T (nhân kết quả với F chuyển vị)
  //
  //  Kết quả đại số đóng (closed-form) sau khi khai triển:

  float p00 = _P00, p01 = _P01, p02 = _P02;
  float p11 = _P11, p12 = _P12;
  float p22 = _P22;

  // Bước A: Tính FP = F * P (chỉ 3 hàng × 3 cột, nhiều phần tử 0 nên rút gọn)
  //   hàng 0 của FP:  FP[0,j] = 1*P[0,j] + dt*P[1,j] + (-dt²/2)*P[2,j]
  //   hàng 1 của FP:  FP[1,j] = 1*P[1,j] + (-dt)*P[2,j]
  //   hàng 2 của FP:  FP[2,j] = 1*P[2,j]
  float FP00 = p00 + dt * p01 - (dt2 / 2.0f) * p02; // FP hàng 0, cột 0
  float FP01 = p01 + dt * p11 - (dt2 / 2.0f) * p12; // FP hàng 0, cột 1
  float FP02 = p02 + dt * p12 - (dt2 / 2.0f) * p22; // FP hàng 0, cột 2

  float FP10 =
      p01 - dt * p02; // FP hàng 1, cột 0  (lưu ý P đối xứng: P[1,0]=p01)
  float FP11 = p11 - dt * p12; // FP hàng 1, cột 1
  float FP12 = p12 - dt * p22; // FP hàng 1, cột 2

  float FP20 = p02; // FP hàng 2, cột 0  (F hàng 2 = [0 0 1])
  float FP21 = p12; // FP hàng 2, cột 1
  float FP22 = p22; // FP hàng 2, cột 2

  // Bước B: Tính FPFt[i,j] = FP[i,:] · F[j,:]^T
  //   = FP[i,0]*F[j,0] + FP[i,1]*F[j,1] + FP[i,2]*F[j,2]
  //   Với F[j,0]=1, F[j,1]=dt, F[j,2]=-dt²/2  (hàng j=0)
  //       F[j,0]=0, F[j,1]=1,  F[j,2]=-dt     (hàng j=1)
  //       F[j,0]=0, F[j,1]=0,  F[j,2]=1       (hàng j=2)

  // Process noise Q (mô hình nhiễu gia tốc trắng cường độ _Q)
  const float Qpp = _Q * dt3 / 3.0f; // Đóng góp vào phương sai vị trí
  const float Qpv = _Q * dt2 / 2.0f; // Tương quan chéo vị trí-vận tốc
  const float Qvv = _Q * dt;         // Đóng góp vào phương sai vận tốc
  const float Qbb =
      _Q * 0.01f * dt; // Bias drift (nhỏ hơn accel noise ~100 lần)

  // P_new = FPFt + Q
  _P00 = FP00 + FP01 * dt - FP02 * (dt2 / 2.0f) + Qpp; // FP[0,:]·F[0,:]^T
  _P01 = FP01 - FP02 * dt + Qpv;                       // FP[0,:]·F[1,:]^T
  _P02 = FP02;                                         // FP[0,:]·F[2,:]^T

  _P11 = FP11 - FP12 * dt + Qvv; // FP[1,:]·F[1,:]^T
  _P12 = FP12;                   // FP[1,:]·F[2,:]^T

  _P22 = FP22 + Qbb; // FP[2,:]·F[2,:]^T
}

// =============================================================================
//  _scalarUpdate() — Hàm nội bộ, cập nhật một kênh đo GPS tại một thời điểm
//
//  Đây là trái tim của Sequential Scalar Update. Với mỗi kênh đo:
//
//  1. Tính innovation:  y   = z - H*x        (sai lệch đo vs dự báo)
//  2. Tính phương sai:  S   = H*P*H^T + R    (vô hướng — scalar)
//  3. Tính Kalman Gain: K   = P*H^T / S      (vector 3×1)
//  4. Cập nhật state:   x   = x + K*y
//  5. Thu hẹp P:        P   = (I - K*H) * P  (Joseph form đơn giản hóa)
//
//  Trong đó H = [H_p, H_v, H_b] là vector hàng quan sát.
//  Khi đo vị trí: H = [1, 0, 0] — chỉ quan sát p.
//  Khi đo vận tốc: H = [0, 1, 0] — chỉ quan sát v.
// =============================================================================
void Kalman2D_Position::_scalarUpdate(float H_p, float H_v, float H_b, float z,
                                      float R) {
  // --- Bước A: Innovation y = z - H·x ---
  float y = z - (H_p * _p + H_v * _v + H_b * _b);

  // --- Bước B: S = H·P·H^T + R (tích P với vector H, rồi nhân tiếp H — đây là
  // scalar) --- Tính P·H^T trước (vector 3×1):
  //   PH[0] = P[0,0]*H_p + P[0,1]*H_v + P[0,2]*H_b
  //   PH[1] = P[1,0]*H_p + P[1,1]*H_v + P[1,2]*H_b   (lưu ý P đối xứng:
  //   P10=P01, P20=P02) PH[2] = P[2,0]*H_p + P[2,1]*H_v + P[2,2]*H_b
  float PH0 = _P00 * H_p + _P01 * H_v + _P02 * H_b;
  float PH1 = _P01 * H_p + _P11 * H_v + _P12 * H_b; // P10 = P01
  float PH2 = _P02 * H_p + _P12 * H_v + _P22 * H_b; // P20 = P02, P21 = P12

  // S = H·PH = H_p*PH[0] + H_v*PH[1] + H_b*PH[2] + R
  float S = H_p * PH0 + H_v * PH1 + H_b * PH2 + R;

  // Bảo vệ chia zero (không xảy ra trong thực tế nhưng an toàn)
  if (S < 1e-9f)
    return;

  // --- Bước C: Kalman Gain K = PH / S (vector 3×1) ---
  float K0 = PH0 / S; // Gain cho vị trí p
  float K1 = PH1 / S; // Gain cho vận tốc v
  float K2 = PH2 / S; // Gain cho bias b

  // --- Bước D: Cập nhật trạng thái x = x + K*y ---
  _p += K0 * y;
  _v += K1 * y;
  _b += K2 * y;

  // --- Bước E: Thu hẹp P = (I - K*H) * P ---
  // Sau khi đo, ta TIN TƯỞNG HƠN → P phải nhỏ lại.
  // Công thức: P_new[i,j] = P[i,j] - K[i] * (H·P)[j]
  //   Trong đó (H·P)[j] = H_p*P[0,j] + H_v*P[1,j] + H_b*P[2,j]
  //   Nhưng vì P đối xứng và chúng ta đã tính PH = P·H^T,
  //   ta dùng: P_new = P - K * PH^T   (PH^T chính là hàng ngang HP)
  //
  //  Tính HP (hàng) = (P·H^T)^T = hàng ngang của P nhân H:
  //    HP[0] = P[0,0]*H_p + P[1,0]*H_v + P[2,0]*H_b = PH0 (vì P đối xứng)
  //    HP[1] = PH1, HP[2] = PH2
  //  Vì P đối xứng nên HP[j] = PH[j] ← tiết kiệm tính toán!

  _P00 -= K0 * PH0;
  _P01 -= K0 * PH1;
  _P02 -= K0 * PH2;
  _P11 -= K1 * PH1;
  _P12 -= K1 * PH2;
  _P22 -= K2 * PH2;

  // Ép P luôn đối xứng và dương (phòng lỗi tích lũy số thực)
  if (_P00 < 1e-6f)
    _P00 = 1e-6f;
  if (_P11 < 1e-6f)
    _P11 = 1e-6f;
  if (_P22 < 1e-9f)
    _P22 = 1e-9f;
}

// =============================================================================
//  update() — Gọi khi GPS có dữ liệu mới (~10Hz)
//
//  Chiến lược Sequential Scalar Update:
//    1. Kiểm tra gate vị trí (lọc nhiễu vọt GPS)
//    2. Update kênh vị trí (H = [1, 0, 0])
//    3. Update kênh vận tốc (H = [0, 1, 0])
//
//  Ưu điểm so với update đồng thời (joint update):
//    - Không cần nghịch đảo ma trận 2×2 hay 3×3.
//    - Chỉ chia một số vô hướng S mỗi lần → đơn giản, ổn định số học.
//    - Toán học tương đương update đồng thời khi R12 = 0 (vị trí và vận tốc
//    không tương quan).
// =============================================================================
bool Kalman2D_Position::update(float gpsPos, float gpsVel, bool useVel) {
  // --- Bước 1: Kiểm tra gate vị trí ---
  // Nếu GPS nhảy quá xa (> _gatePos mét), có thể là nhiễu multipath hoặc packet
  // lỗi.
  float innovPos = gpsPos - _p;

  if (fabsf(innovPos) > _gatePos) {
    _consecutiveGateFail++;

    // Nếu GPS liên tục bị từ chối > 1 giây (10 lần * 100ms), drone đã thực sự
    // bay xa. → Reset cứng: tin hoàn toàn vào GPS, bỏ ước lượng cũ.
    if (_consecutiveGateFail > 10) {
      _jumpAccum += (gpsPos - _p); // Lưu độ lệch bước nhảy để PosHold dời target tương ứng
      _p = gpsPos;
      if (useVel) {
        _v = gpsVel;
      }
      _b = 0.0f; // Reset bias — không còn biết offset cũ nữa
      _P00 = _Rpos;
      _P01 = 0.0f;
      _P02 = 0.0f;
      _P11 = useVel ? _Rvel : 1.0f;
      _P12 = 0.0f;
      _P22 = 0.1f;
      _consecutiveGateFail = 0;
      return true; // Trả về true: đã cập nhật (dù là reset cứng)
    }
    return false; // Từ chối gói GPS nhiễu, giữ nguyên ước lượng cũ
  }
  _consecutiveGateFail = 0;

  // --- Bước 2: Update kênh VỊ TRÍ (H_pos = [1, 0, 0]) ---
  // Sau bước này, _p, _v, _b và P được cập nhật lần 1.
  _scalarUpdate(1.0f, 0.0f, 0.0f, gpsPos, _Rpos);

  // --- Bước 3: Update kênh VẬN TỐC (H_vel = [0, 1, 0]) ---
  // Chỉ cập nhật khi có vận tốc Doppler thật từ gói nhị phân UBX-NAV-PVT.
  // Nếu GPS rơi về NMEA (useVel == false), tuyệt đối bỏ qua để tránh đập 0.00 m/s giả vào Kalman!
  if (useVel) {
    _scalarUpdate(0.0f, 1.0f, 0.0f, gpsVel, _Rvel);
  }

  return true;
}
