#ifndef MISSION_MANAGER_H
#define MISSION_MANAGER_H

#include "MissionTypes.h"
#include <Arduino.h>
#include <atomic>

// =============================================================================
//      QUẢN LÝ LƯU TRỮ LỘ TRÌNH ĐỘC LẬP (CHUẨN PX4 DATAMAN + INAV NVS)
// =============================================================================
// - Ngân hàng kép Ping-Pong (_slots[2][50]) với rào cản phần cứng std::atomic
// - Lưu 1 Blob nguyên tử vào Flash NVS kèm CRC32 (bỏ qua ghi thừa nếu trùng khớp)
// - Đóng gói kín trạng thái ghi nền & ACK bền vững (0 biến cờ rác toàn cục)
// =============================================================================

class MissionManager {
public:
    static const uint8_t MAX_WP = 50;

private:
    // 1. Ngân hàng kép Ping-Pong (Core 0 nạp vào ngăn dự phòng, Core 1 đọc ngăn hoạt động)
    MissionWaypoint      _slots[2][MAX_WP];
    uint8_t              _slotCounts[2];
    uint32_t             _slotCrcs[2];
    std::atomic<uint8_t> _activeSlot{0};
    uint8_t              _flightSlot; // Chốt cứng suốt chuyến bay (STANDBY -> LANDED)

    // 2. Trạng thái phiên nạp tuần tự Stop-and-Wait (Idempotent chống nhân đôi điểm)
    uint8_t              _uploadExpectedIdx;
    uint8_t              _uploadExpectedTotal;

    // 3. Cờ nội bộ cho luồng ghi nền Flash NVS & hoãn ACK điểm cuối cho tới khi ghi xong Flash
    std::atomic<bool>    _pendingSave{false};
    std::atomic<bool>    _isSavingNvs{false};
    std::atomic<bool>    _pendingAck{false};
    uint8_t              _pendingAckIdx;

    static uint32_t computeCrc32(const uint8_t* data, size_t len);
    static bool     validateItem(uint8_t action, int32_t lat_e7, int32_t lon_e7,
                                 float alt_m, float stayTime_s, float radius_m);
    bool            writeActiveSlotToNVS();

public:
    MissionManager();

    // Khởi động: tự khôi phục kịch bản đã lưu trong Flash NVS (gọi trong setup())
    bool     loadFromNVS();

    // Xử lý ghi nền xuống Flash NVS khi DISARM & phát ACK sau khi ghi xong (gọi ở Task_Telemetry)
    void     processBackgroundSave(bool isArmed);

    // Kiểm tra đang có tác vụ ghi Flash Mission hay không (dùng để khóa tạm lệnh ARM ~15ms)
    bool     isNvsBusy() const {
        return _pendingSave.load(std::memory_order_acquire) ||
               _isSavingNvs.load(std::memory_order_acquire);
    }

    // Giao diện giao tiếp không dây (Push / Pull đối xứng cho EspNowManager)
    uint8_t  handleWriteItem(uint8_t wpIndex, uint8_t totalWps, uint8_t action,
                             int32_t lat_e7, int32_t lon_e7, float alt_m,
                             float stayTime_s, float acceptanceRadius_m,
                             bool isArmed, bool &outSendAckNow);
    bool     handleClear(bool isArmed);
    bool     getActiveItem(uint8_t index, MissionWaypoint &outWp, uint8_t &outTotal) const;
    uint8_t  getActiveCount() const {
        return _slotCounts[_activeSlot.load(std::memory_order_acquire)];
    }
    uint32_t getActiveCrc32() const {
        return _slotCrcs[_activeSlot.load(std::memory_order_acquire)];
    }

    // Giao diện Lock-Free cho ModeAutoMission trên Core 1 (500Hz)
    uint8_t                latchFlightSlot();
    uint8_t                getFlightCount() const { return _slotCounts[_flightSlot]; }
    const MissionWaypoint& getFlightItem(uint8_t index) const { return _slots[_flightSlot][index]; }
    const MissionWaypoint* getActiveArray(uint8_t &outCount) const {
        uint8_t slot = _activeSlot.load(std::memory_order_acquire);
        outCount = _slotCounts[slot];
        return _slots[slot];
    }
};

extern MissionManager missionManager;

#endif // MISSION_MANAGER_H
