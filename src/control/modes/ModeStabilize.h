#ifndef MODE_STABILIZE_H
#define MODE_STABILIZE_H

#include "FlightMode.h"
#include "../Controller.h"
#include "../../drivers/RC_Receiver.h"

// Chế độ bay tự cân bằng cơ bản (Stabilize Mode)
// Người lái trực tiếp làm chủ tay ga, FC tự động cân bằng góc nghiêng Roll/Pitch
class ModeStabilize : public FlightMode {
public:
    void setupMode() override;
    void run(const RCData& rcData, float roll_est, float pitch_est, 
             float gyroX, float gyroY, float gyroZ, float dt) override;
    void exitMode() override;
};

extern ModeStabilize modeStabilize;

#endif // MODE_STABILIZE_H
