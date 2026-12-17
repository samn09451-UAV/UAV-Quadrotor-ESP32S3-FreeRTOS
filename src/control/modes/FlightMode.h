#ifndef FLIGHT_MODE_H
#define FLIGHT_MODE_H

struct RCData;

// Lớp cơ sở trừu tượng (Interface) định nghĩa các chế độ bay của Drone (Stabilize, AltHold, PosHold)
class FlightMode {
public:
    virtual void setupMode() = 0; // Cấu hình khi vừa kích hoạt chế độ bay
    virtual void run(const RCData& rcData, float roll_est, float pitch_est, 
                     float gyroX, float gyroY, float gyroZ, float dt) = 0; // Vòng lặp thực thi chính
    virtual void exitMode() = 0;  // Dọn dẹp trạng thái khi thoát chế độ bay
};

#endif // FLIGHT_MODE_H
