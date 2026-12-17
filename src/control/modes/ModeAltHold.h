#ifndef MODE_ALTHOLD_H
#define MODE_ALTHOLD_H

#include "FlightMode.h"
#include "../alt_hold.h"
#include "../Controller.h"
#include "../../drivers/RC_Receiver.h"

// Chế độ bay tự động giữ độ cao (AltHold Mode)
// FC tự động điều khiển tay ga giữ độ cao cố định khi buông cần lái ở giữa (1500us ± 50us)
class ModeAltHold : public FlightMode {
private:
    bool  takeoff_triggered;       // Cờ xác nhận đã kích hoạt cất cánh
    bool  is_alt_locked;           // Cờ báo đang khóa độ cao đứng im
    float target_altitude;         // Độ cao mục tiêu khóa giữ (m)
    float throttle_entry_center;   // Mốc ga trung tâm tạm thời khi chuyển chế độ giữa không trung
    bool  is_throttle_remapped;    // Cờ báo đang bật Remap điểm trung tâm tạm thời

public:
    void setupMode() override;
    void run(const RCData& rcData, float roll_est, float pitch_est, 
             float gyroX, float gyroY, float gyroZ, float dt) override;
    void exitMode() override;
    void updateDisarmedSupervision();
    
    float getTargetAltitude() const { return target_altitude; }
    bool getIsAltLocked() const { return is_alt_locked; }
};

extern ModeAltHold modeAltHold;

#endif // MODE_ALTHOLD_H
