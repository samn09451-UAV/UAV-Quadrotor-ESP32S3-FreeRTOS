#ifndef POSITION_CONTROLLER_CORE_H
#define POSITION_CONTROLLER_CORE_H

#include <Arduino.h>

// =============================================================================
//               LỚP 1: BỘ ĐIỀU KHIỂN VỊ TRÍ CỐT LÕI (CORE CONTROLLER)
// =============================================================================
// NGUYÊN TẮC THIẾT KẾ:
//  - Đây là file "thuần lý thuyết điều khiển tự động" (Pure Control Theory).
//  - KHÔNG chứa code xử lý lỗi, KHÔNG chứa FSM, KHÔNG chứa bộ lọc phức tạp.
//  - Chỉ thực hiện ĐÚNG 3 VÒNG LẶP CASCADE KINH ĐIỂN:
//       [Sai số Vị trí (m)]    ──> Vòng 1: Pos P     ──> [Vận tốc mong muốn (m/s)]
//       [Sai số Vận tốc (m/s)] ──> Vòng 2: Vel PID   ──> [Gia tốc yêu cầu (m/s²)]
//       [Gia tốc yêu cầu]      ──> Vòng 3: Động học  ──> [Góc nghiêng Roll/Pitch (°)]
// =============================================================================

class PositionControllerCore {
private:
    // Lực bù tích phân khâu I để chống gió (m/s²)
    float iTermNorth_mps2 = 0.0f;
    float iTermEast_mps2  = 0.0f;

public:
    PositionControllerCore();

    // Reset bộ tích phân khâu I
    void reset();

    // =========================================================================
    // VÒNG 1: TỪ SAI SỐ VỊ TRÍ (m) ──> TÍNH VẬN TỐC MONG MUỐN (m/s)
    // =========================================================================
    void computeDesiredVelocity(float errorNorth_m, float errorEast_m,
                                float posKp, float maxBrakingAccel_mps2, float maxVelocity_mps,
                                float &outDesiredVelNorth_mps, float &outDesiredVelEast_mps,
                                float &outDvDe_slope);

    // =========================================================================
    // VÒNG 2: TỪ SAI SỐ VẬN TỐC (m/s) ──> TÍNH GIA TỐC YÊU CẦU (m/s²)
    // =========================================================================
    void computeDesiredAcceleration(float velErrorNorth_mps, float velErrorEast_mps,
                                    float feedbackAccelNorth_mps2, float feedbackAccelEast_mps2,
                                    float kP, float kI, float kD,
                                    float dt, bool allowIntegralAccumulation,
                                    float maxIntegralAccel_mps2,
                                    float &outAccelNorth_mps2, float &outAccelEast_mps2,
                                    float &outITermNorth_mps2, float &outITermEast_mps2);

    // =========================================================================
    // VÒNG 3: TỪ GIA TỐC TRÁI ĐẤT (m/s²) ──> TÍNH GÓC NGHIÊNG ROLL / PITCH (°)
    // =========================================================================
    void convertAccelerationToTilt(float accelNorth_mps2, float accelEast_mps2,
                                   float currentYawDeg, float maxLeanAngleDeg,
                                   bool pitchNoseDownPositive,
                                   float &outTargetRollDeg, float &outTargetPitchDeg);

    // Thuật toán hãm tốc căn bậc hai kinh điển (sqrtController)
    static float sqrtVelocityController(float error_m, float kp, float max_accel_mps2);
};

#endif // POSITION_CONTROLLER_CORE_H
