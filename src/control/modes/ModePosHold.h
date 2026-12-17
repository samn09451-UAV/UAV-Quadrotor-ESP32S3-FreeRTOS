#ifndef MODE_POSHOLD_H
#define MODE_POSHOLD_H

#include "FlightMode.h"
#include "../PosHold.h"
#include "../alt_hold.h"
#include "../Controller.h"
#include "../../drivers/RC_Receiver.h"

// =============================================================================
//                    CÁC TIÊU CHUẨN AN TOÀN GPS & GIÁM SÁT
// =============================================================================
#define POSHOLD_MIN_SATS                6       // Tối thiểu 6 vệ tinh
#define POSHOLD_MIN_FIX                 3       // Bắt buộc chế độ 3D-Fix
#define POSHOLD_MAX_HDOP                2.5f    // Sai số hình học HDOP tối đa cho phép

// Chu kỳ và ngưỡng thời gian giám sát an toàn (đơn vị: mili-giây)
#define POSHOLD_GPS_POLL_INTERVAL_MS    50      // Đọc trạng thái cảm biến ở tần số 20Hz (tiết kiệm CPU)
#define POSHOLD_GPS_STABLE_REQUIRED_MS  0       // 0ms: Kích hoạt PosHold tức thì, không chờ đợi
#define POSHOLD_GPS_LOST_TIMEOUT_MS     500     // Mất GPS quá 500ms liên tục mới nhả quyền cho phi công bay tay
#define POSHOLD_GPS_MAX_DATA_AGE_MS     1500    // Quá 1500ms không có bản tin GPS mới -> coi như mất tín hiệu

// =============================================================================
//          CHẾ ĐỘ BAY GIỮ VỊ TRÍ — LOGIC JOOP BROKKING (MỎ NEO CỐ ĐỊNH)
// =============================================================================
//  - Trục Z: Giữ tự động bằng AltHold.
//  - Trục XY: GPS tính góc sửa sai, CỘNG TRỰC TIẾP với góc cần lái.
//  - Buông cần lái → Drone tự bay ngược về điểm neo ban đầu.
//  - Muốn đổi mốc: Gạt tắt PosHold → bay đi → gạt bật lại.
// =============================================================================
class ModePosHold : public FlightMode {
private:
    bool     is_gps_quality_acceptable; // Cờ báo chất lượng tín hiệu GPS đạt tiêu chuẩn
    bool     is_position_control_active;// True khi thuật toán PosHold đang điều khiển

    // Biến giám sát trễ thời gian (Hysteresis) để tránh nhấp nháy chuyển mode
    uint32_t last_gps_poll_timestamp_ms;
    uint32_t gps_became_good_timestamp_ms;
    uint32_t gps_became_bad_timestamp_ms;
    bool     is_gps_currently_good;

    // Quản lý giữ độ cao Z (AltHold)
    bool     is_altitude_locked;
    float    target_altitude_m;

    // Chống tích lũy tích phân ga khi drone còn nằm dưới mặt đất
    bool     has_takeoff_triggered;
    float    throttle_entry_center_pwm;
    bool     is_throttle_remapped;

    // Hàm giám sát nội bộ
    void     superviseGpsSignal();       // Kiểm tra chất lượng GPS ở 20Hz có trễ
    void     supervisePositionEngage();  // Quyết định khi nào bật/tắt quyền điều khiển của PosHold

public:
    void setupMode() override;
    void run(const RCData& rcData, float roll_est, float pitch_est,
             float gyroX, float gyroY, float gyroZ, float dt) override;
    void exitMode() override;
    void updateDisarmedSupervision();

    // Kiểm tra chất lượng bản tin GPS
    bool checkGpsQuality(uint8_t numSV, uint8_t fixType, float hdop);

    // Kiểm tra PosHold có đang thực sự can thiệp góc lái hay không
    bool isPositionControlActive() const { return is_position_control_active; }

    // Trả về trạng thái khóa độ cao & độ cao mục tiêu (phục vụ Telemetry & Log GCS)
    bool  getIsAltLocked() const    { return is_altitude_locked; }
    float getTargetAltitude() const { return target_altitude_m; }
};

extern ModePosHold modePosHold;

#endif // MODE_POSHOLD_H
