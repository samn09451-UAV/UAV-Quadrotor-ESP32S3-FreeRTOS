#ifndef KALMAN2D_POSITION_H
#define KALMAN2D_POSITION_H

#include <Arduino.h>
#include <stdint.h>

// =============================================================================
//  Kalman2D_Position  
//  Ước lượng VỊ TRÍ + VẬN TỐC một trục ngang (Bắc hoặc Đông)
// =============================================================================
//
//  Tại sao lại dùng Kalman?
//  - IMU (gia tốc) chạy 500Hz → tích phân nhanh, mượt, nhưng bị trôi theo thời gian.
//  - GPS chạy 10Hz → chính xác tuyệt đối, nhưng giật cục và nhiễu.
//  - Kalman kết hợp cả hai: mượt như IMU + chính xác tuyệt đối như GPS.
//
//  Vector trạng thái (State): x = [ p, v, b ]
//    p = vị trí (m)          : đo từ điểm gốc takeoff
//    v = vận tốc (m/s)       : dọc theo trục ngang
//    b = bias gia tốc (m/s²) : sai số hệ thống của IMU (nhiệt độ, sai tư thế ±1° ~ 0.17 m/s²)
//
//  Ưu điểm so với v1 (2 trạng thái):
//    1. State "bias b" hấp thụ offset accel → drone không trôi chậm khi bay PosHold.
//    2. Ma trận Q đúng vật lý (nhiễu gia tốc trắng): Qpp=q*dt³/3, Qpv=q*dt²/2, Qvv=q*dt
//    3. Update từng kênh GPS riêng (Sequential Scalar) → tránh nghịch đảo ma trận 3×3.
//
//  Cách dùng:
//    1. Gọi reset() sau khi có GPS fix đầu tiên.
//    2. Gọi predict(accel, dt) mỗi chu kỳ IMU (500Hz).
//    3. Gọi update(gpsPos, gpsVel) mỗi khi GPS có dữ liệu mới (10Hz).
// =============================================================================

class Kalman2D_Position {
public:
    // -------------------------------------------------------------------------
    //  Constructor
    //  q_accel   : Cường độ nhiễu gia tốc IMU (m/s²)². Lớn → bám GPS nhanh hơn.
    //              Ví dụ: 0.5f (drone nhỏ, rung nhiều) / 0.2f (drone lớn, ổn định)
    //  r_gpsPos  : Phương sai nhiễu vị trí GPS (m²). Thường (1.5m)² = 2.25f
    //  r_gpsVel  : Phương sai nhiễu vận tốc GPS (m/s)². Thường (0.2 m/s)² = 0.04f
    // -------------------------------------------------------------------------
    Kalman2D_Position(float q_accel = 0.5f,
                      float r_gpsPos = 2.25f,
                      float r_gpsVel = 0.04f);

    // Reset toàn bộ về trạng thái khởi điểm (gọi khi GPS fix lần đầu)
    void reset();

    // -------------------------------------------------------------------------
    //  predict() — Gọi 500Hz cùng với chu kỳ IMU
    //  accel : gia tốc ngang đã bù trọng lực, đã xoay về hệ tọa độ Inertial (m/s²)
    //  dt    : thời gian bước (s), thường 0.002s
    // -------------------------------------------------------------------------
    void predict(float accel, float dt);

    // -------------------------------------------------------------------------
    //  update() — Gọi khi GPS có dữ liệu mới (~10Hz)
    //  gpsPos : vị trí GPS đã quy về mét từ điểm gốc (m)
    //  gpsVel : vận tốc Doppler GPS (m/s)
    //  useVel : true khi có vận tốc Doppler thật (UBX-NAV-PVT), false khi rơi về NMEA
    //           (tránh đập vận tốc giả 0.00 m/s làm mù khâu phanh của PosHold!)
    //  Trả về true nếu GPS được chấp nhận, false nếu bị lọc (nhiễu quá lớn)
    // -------------------------------------------------------------------------
    bool update(float gpsPos, float gpsVel, bool useVel = true);

    // Lấy kết quả ước lượng
    float getPosition() const { return _p; }   // Vị trí mượt (m)
    float getVelocity() const { return _v; }   // Vận tốc mượt (m/s)
    float getBias()     const { return _b; }   // Bias gia tốc ước lượng (m/s²)

    // Chỉnh tham số nhiễu runtime (không cần reset)
    void setQ(float q_accel)                  { _Q = q_accel; }
    void setR(float r_gpsPos, float r_gpsVel) { _Rpos = r_gpsPos; _Rvel = r_gpsVel; }
    void setGatePos(float meters)             { _gatePos = meters; }
    void setInnovationGate(float meters)      { _gatePos = meters; }

    // Kiểm tra sức khỏe bộ lọc (P không phân kỳ, giá trị không NaN/Inf)
    bool isHealthy() const {
        return !isnan(_p) && !isnan(_v) && !isnan(_b) &&
               !isinf(_p) && !isinf(_v) && !isinf(_b) &&
               (_P00 >= 0.0f) && (_P00 < 100.0f) &&
               (_consecutiveGateFail < 10);
    }

    // Độ lệch chuẩn ước lượng vị trí: sigma = sqrt(P00)
    float getPosSigma() const {
        return (_P00 > 0.0f) ? sqrtf(_P00) : 0.0f;
    }

    // Lấy và xóa độ dịch chuyển vị trí do reset cứng khi GPS nhảy
    bool consumeJump(float &delta_m) {
        if (fabsf(_jumpAccum) > 0.001f) {
            delta_m = _jumpAccum;
            _jumpAccum = 0.0f;
            return true;
        }
        delta_m = 0.0f;
        return false;
    }

private:
    float _jumpAccum; // Tích lũy bước nhảy vị trí khi reset cứng
    // -------------------------------------------------------------------------
    //  Trạng thái ước lượng
    // -------------------------------------------------------------------------
    float _p;  // Vị trí (m)
    float _v;  // Vận tốc (m/s)
    float _b;  // Bias gia tốc (m/s²)

    // -------------------------------------------------------------------------
    //  Ma trận hiệp phương sai P (3×3, đối xứng → chỉ lưu 6 phần tử tam giác trên)
    //
    //       [ _P00  _P01  _P02 ]   [ p-p  p-v  p-b ]
    //   P = [ _P01  _P11  _P12 ] = [ p-v  v-v  v-b ]
    //       [ _P02  _P12  _P22 ]   [ p-b  v-b  b-b ]
    //
    //  Ý nghĩa: P[i][j] = mức độ không chắc chắn giữa trạng thái i và j.
    //  P lớn = chưa biết nhiều. P nhỏ = rất tự tin.
    // -------------------------------------------------------------------------
    float _P00, _P01, _P02;
    float       _P11, _P12;
    float             _P22;

    // -------------------------------------------------------------------------
    //  Tham số nhiễu
    // -------------------------------------------------------------------------
    float _Q;    // Cường độ nhiễu gia tốc IMU (m/s²)² — Process noise
    float _Rpos; // Phương sai vị trí GPS (m²)          — Measurement noise
    float _Rvel; // Phương sai vận tốc GPS (m/s)²       — Measurement noise

    // -------------------------------------------------------------------------
    //  Lọc gai nhiễu GPS (Innovation Gating)
    // -------------------------------------------------------------------------
    float   _gatePos;            // Ngưỡng từ chối GPS khi vị trí nhảy quá mạnh (mét)
    uint8_t _consecutiveGateFail; // Đếm số lần GPS bị từ chối liên tiếp

    // -------------------------------------------------------------------------
    //  Hàm nội bộ: Update một kênh đo GPS riêng lẻ (Sequential Scalar Update)
    //
    //  Ý tưởng: thay vì update vị trí + vận tốc cùng một lúc (cần nghịch đảo 2×2),
    //  ta update từng kênh một — mỗi lần chỉ chia một số vô hướng (scalar).
    //  Kết quả toán học hoàn toàn tương đương nhưng đơn giản hơn nhiều.
    //
    //  H_p, H_v, H_b : hệ số quan sát (H row), thường là 1 hoặc 0
    //  z              : giá trị GPS đo được (vị trí hoặc vận tốc)
    //  R              : phương sai nhiễu của kênh đó (_Rpos hoặc _Rvel)
    // -------------------------------------------------------------------------
    void _scalarUpdate(float H_p, float H_v, float H_b, float z, float R);
};

#endif // KALMAN2D_POSITION_H
