#ifndef RC_RECEIVER_H
#define RC_RECEIVER_H

#include <Arduino.h>

// -------------------------------------------------------
// Struct RCData GIỮ NGUYÊN 100% — không ảnh hưởng FlightTasks, PID, Telemetry
// -------------------------------------------------------
struct RCData {
    float roll;
    float pitch;
    float yaw;
    float throttle;
    float arm;
    float mode;
    bool isFailsafe; // Cờ báo hiệu mất tín hiệu (Mất sóng hoặc đứt dây)

    // Mapped PWM values for GCS calibration display (1000 - 2000 us)
    uint16_t rollPWM;
    uint16_t pitchPWM;
    uint16_t yawPWM;
    uint16_t ch6PWM;     // Kênh 6 PWM (1000 - 2000 us) cho núm xoay tuning
    float    ch6;        // Kênh 6 dạng float
    uint16_t ch8PWM;     // Kênh 8 PWM (1000 - 2000 us) cho công tắc Auto Mission
    float    ch8;        // Kênh 8 dạng float
};

// Cấu trúc profile giao thức quét tự động
struct ProtocolProfile {
    const char* name;
    uint32_t    baud;
    uint32_t    config;
    bool        invert;
};

class RC_Receiver {
private:
    uint16_t _rcChannelsRaw[16]; // 16 kênh thô (giá trị 172 - 1811)
    uint8_t  _rxBuffer[64];      // Buffer tích lũy bytes từ Serial1
    uint8_t  _rxIdx;             // Con trỏ vị trí ghi tiếp trong buffer

    // Biến nội bộ lưu trạng thái lái
    float rollAngle;
    float pitchAngle;
    float yawRate;
    float throttlePWM;
    float armPWM;   // Kênh 5
    float modePWM;  // Kênh 7

    // Member variables for GCS live display
    uint16_t rollPWM;
    uint16_t pitchPWM;
    uint16_t yawPWM;
    float    ch6PWM_val;  // Kênh 6 (1000 - 2000 us)
    uint16_t ch6PWM;
    float    ch8PWM_val;  // Kênh 8 (1000 - 2000 us)
    uint16_t ch8PWM;

    // --- BIẾN FAILSAFE ---
    uint32_t lastSignalTime;
    bool failsafeActive;
    const uint32_t FAILSAFE_TIMEOUT = 1000; // Ngưỡng chống đứt dây: 1000 ms

    // Cấu hình giới hạn Calib
    int chMin[8] = {172, 172, 172, 172, 172, 172, 172, 172};
    int chMax[8] = {1811, 1811, 1811, 1811, 1811, 1811, 1811, 1811};
    SemaphoreHandle_t _mutex; // Khóa bảo vệ dữ liệu đa luồng

    // Thống kê chẩn đoán
    uint32_t totalBytesReceived;
    uint32_t totalPacketsReceived;

    // Quản lý quét và tự động khóa giao thức (CRSF 420k, CRSF 115k, SBUS Invert, SBUS Non-Invert)
    uint8_t  _currentProfile;
    bool     _isProtocolLocked;
    uint32_t _lastProfileSwitchTime;

    static uint8_t crsfCRC8(const uint8_t* buf, uint8_t len);
    void unpackChannels(const uint8_t* p);
    bool parseByteAuto(uint8_t b);
    void applyProfile(uint8_t idx);

public:
    RC_Receiver();
    void init();
    bool update();
    void runCalibration(); // Hàm hiệu chuẩn tay cầm và lưu vào Flash NVS
    int getRawChannel(int channel); // Lấy giá trị thô phục vụ giám sát và gán kênh

    uint32_t getTotalBytes() const { return totalBytesReceived; }
    uint32_t getTotalPackets() const { return totalPacketsReceived; }
    const char* getActiveProtocol() const;

    // --- CẢI TIẾN ĐA LUỒNG: Đọc gộp tất cả kênh tay cầm cùng lúc ---
    bool readRCData(RCData &out);

    // ── GETTERS ───────────────────────────────────────────────────────────
    float getRoll();
    float getPitch();
    float getYaw();
    float getThrottle();
    float getArmChannel();
    float getModeChannel();
    float getCh6Channel();
    uint16_t getCh6PWM();
    float getCh8Channel();
    uint16_t getCh8PWM();

    // ── HÀM GỬI TELEMETRY CRSF VỀ TAY CẦM TX15 (NẾU DÙNG CRSF) ───────────
    void sendAttitude(float roll_deg, float pitch_deg, float yaw_deg);
    void sendVario(float vspeed_mps);
    void sendFlightMode(const char* modeStr);
    void sendGps(float lat, float lon, float spd_kmh,
                 float heading_deg, float alt_m, uint8_t sats);
};

extern RC_Receiver rc;

#endif