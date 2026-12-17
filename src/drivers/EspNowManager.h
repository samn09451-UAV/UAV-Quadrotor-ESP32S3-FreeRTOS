#ifndef ESP_NOW_MANAGER_H
#define ESP_NOW_MANAGER_H

#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>

enum DeviceRole { ROLE_DRONE, ROLE_GCS };
enum MessageType { PING, CONNECT_ACK, TELEMETRY, PID_TUNING, TEXT_MSG, GCS_CMD, GPS_DATA,
                   PARAM_SET,         // 7: GCS → Drone: ghi một tham số
                   PARAM_REQUEST,     // 8: GCS → Drone: yêu cầu đọc toàn bộ tham số
                   PARAM_DATA,        // 9: Drone → GCS: phản hồi một tham số
                   IMU_RAW_DATA,      // 10: Drone → GCS: dữ liệu thô cảm biến (ax,ay,az,gx,gy,gz)
                   CH6_TUNE_SET,      // 11: GCS → Drone: cấu hình Tuning núm xoay CH6
                   MISSION_CLEAR_CMD, // 12: GCS → Drone: Xóa sạch nhiệm vụ
                   MISSION_WP_SET,    // 13: GCS → Drone: Nạp 1 Waypoint
                   MISSION_ACK,       // 14: Drone → GCS: Xác nhận trạng thái nạp
                   MISSION_REQUEST,   // 15: GCS → Drone: Yêu cầu đọc lộ trình
                   MISSION_WP_DATA    // 16: Drone → GCS: Trả 1 Waypoint về GCS
};

// Gói tin GCS → Drone: cấu hình Tuning kênh CH6
typedef struct __attribute__((packed)) {
    uint8_t msgType;   // CH6_TUNE_SET = 11
    uint8_t tuneType;  // 0..24
    float   minVal;
    float   maxVal;
} Ch6TunePacket;

typedef struct __attribute__((packed)) {
    uint8_t msgType;     // Gán bằng IMU_RAW_DATA (10)
    float ax, ay, az;    // Gia tốc thô m/s²
    float gx, gy, gz;    // Vận tốc góc thô deg/s
    uint32_t timestamp;  // Thời gian đo mẫu (ms)
} ImuRawPacket;

typedef struct __attribute__((packed)) {
    uint8_t msgType;     // Gán bằng GPS_DATA (6)
    double lat;          // Vĩ độ thực (độ, kiểu double 64-bit)
    double lon;          // Kinh độ thực (độ, kiểu double 64-bit)
    float alt;           // Độ cao MSL (m)
    float speed;         // Tốc độ tổng hợp 2D (m/s): sqrt(velN²+velE²)
    float velN;          // Vận tốc hướng Bắc từ Kalman 2D (m/s) — dùng kiểm tra dấu PosHold
    float velE;          // Vận tốc hướng Đông từ Kalman 2D (m/s) — dùng kiểm tra dấu PosHold
    float hdop;          // Chỉ số DOP
    float hAcc;          // Sai số thô GPS (m)
    float posError2D;    // Sai số vị trí thực tế sau lọc Kalman 2D (m)
    double kalmanLat;    // Vĩ độ thực tế đã lọc Kalman 2D từ Drone (độ, double 64-bit)
    double kalmanLon;    // Kinh độ thực tế đã lọc Kalman 2D từ Drone (độ, double 64-bit)
    uint8_t numSV;       // Số lượng vệ tinh
    uint8_t gpsFix;      // Loại Fix: 0: No, 2: 2D, 3: 3D
    uint32_t timestamp;  // Thời gian đo mẫu
} GpsPacket;

typedef struct __attribute__((packed)) {
    uint8_t msgType; 
    float roll;
    float pitch;
    float yaw;
    float alt;
    float rawAlt;        // Độ cao thô chưa lọc
    float targetAlt;     // Độ cao đích đã chốt (setpoint)
    uint32_t timestamp;
    uint8_t armed;
    uint8_t flightMode;  // Chế độ bay: 0=Stabilize, 1=AltHold, 2=PosHold3D, 3=AutoMission
    uint8_t msgId;       // ID tin nhắn để lọc trùng
    uint8_t msgSeverity; // Mức độ lỗi
    uint16_t rcRoll;     // Dải xung 1000 - 2000 us (Roll)
    uint16_t rcPitch;    // Dải xung 1000 - 2000 us (Pitch)
    uint16_t rcThrottle; // Dải xung 1000 - 2000 us (Throttle)
    uint16_t rcYaw;      // Dải xung 1000 - 2000 us (Yaw)
    uint16_t rcArm;      // Dải xung 1000 - 2000 us (Arm)
    uint16_t rcCh6;      // Dải xung 1000 - 2000 us (Ch6 Tuning Knob)
    uint16_t rcMode;     // Dải xung 1000 - 2000 us (Mode)
    char msgText[48];    // Buffer tin nhắn đủ rộng 48 bytes chứa các chuỗi offset/scale calib
} TelemetryPacket;

// Cấu trúc gói tin cấu hình PID truyền nhận không dây (26 field float + 1 byte msgType = 27 thông số tổng cộng)
typedef struct __attribute__((packed)) {
    uint8_t msgType; // Gán bằng PID_TUNING
    float kp_angle_roll;
    float kp_angle_pitch;
    float kp_angle_yaw; // Hệ số P góc Yaw (Khóa hướng)
    float kp_rate_roll;
    float ki_rate_roll;
    float kd_rate_roll;
    float kp_rate_pitch;
    float ki_rate_pitch;
    float kd_rate_pitch;
    float kp_rate_yaw;
    float ki_rate_yaw;
    float kd_rate_yaw;
    float kp_alt_pos;
    float kp_alt;
    float ki_alt;
    float kd_alt;
    float kp_pos_pos;
    float kp_pos_vel;
    float ki_pos_vel;
    float kd_pos_vel;
    float max_accel_xy;
    float max_vel_xy;
    float max_vel_xy_stick;
    float max_lean_angle_poshold;
    float gyro_lpf;
    float accel_lpf;
    float dterm_lpf;
} PidPacket;

// Gói tin lệnh điều khiển từ GCS
typedef struct __attribute__((packed)) {
    uint8_t msgType; // GCS_CMD
    char cmdChar;    // 'c', 'm', 'r', 'S', 's'
} CommandPacket;

// ── PARAM PACKETS ──────────────────────────────────────────────────────────
// Gói tin GCS → Drone: ghi một tham số (PARAM_SET)
typedef struct __attribute__((packed)) {
    uint8_t msgType;   // PARAM_SET = 7
    char    name[20];  // Tên tham số (VD: "EKF_GYRO_NOISE\0")
    float   value;     // Giá trị mới
} ParamSetPacket;

// Gói tin Drone → GCS: phản hồi một tham số (PARAM_DATA)
typedef struct __attribute__((packed)) {
    uint8_t msgType;   // PARAM_DATA = 9
    char    name[20];  // Tên tham số
    float   value;     // Giá trị hiện tại trên Drone
    uint8_t is_last;   // 1 = đây là tham số cuối cùng (thay cho PARAM_END)
} ParamDataPacket;

// Gói tin GCS → Drone: yêu cầu đọc toàn bộ tham số (PARAM_REQUEST)
typedef struct __attribute__((packed)) {
    uint8_t msgType;   // PARAM_REQUEST = 8
} ParamRequestPacket;

// ── AUTO MISSION PACKETS (100% WIRELESS ESP-NOW) ───────────────────────────
// Gói 1: Lệnh xóa nhiệm vụ cũ (1 byte)
typedef struct __attribute__((packed)) {
    uint8_t msgType;            // MISSION_CLEAR_CMD = 12
} MissionClearPacket;

// Gói 2: Nạp 1 điểm Waypoint từ GCS xuống Drone (24 bytes - Chuẩn WGS-84)
typedef struct __attribute__((packed)) {
    uint8_t msgType;            // MISSION_WP_SET = 13
    uint8_t wpIndex;            // Điểm thứ mấy (0 .. totalWps - 1)
    uint8_t totalWps;           // Tổng số điểm
    uint8_t action;             // 0=Takeoff, 1=WP, 2=Hold, 3=RTL, 4=Land
    int32_t lat_e7;             // Vĩ độ WGS-84 tuyệt đối (* 1e7)
    int32_t lon_e7;             // Kinh độ WGS-84 tuyệt đối (* 1e7)
    float   alt_m;              // Độ cao đích so với Home (m)
    float   stayTime_s;         // Thời gian dừng (s)
    float   acceptanceRadius_m; // Bán kính nhận điểm (m)
} MissionWpPacket;

// Gói 3: Drone phản hồi xác nhận trạng thái nạp (4 bytes)
typedef struct __attribute__((packed)) {
    uint8_t msgType;            // MISSION_ACK = 14
    uint8_t receivedIndex;      // Index điểm vừa nạp
    uint8_t totalStored;        // Tổng số điểm đang lưu trong RAM
    uint8_t status;             // 0=OK, 1=REJECTED_ARMED, 2=FULL (>50 WP), 3=INVALID_DATA
} MissionAckPacket;

// Gói 4: GCS yêu cầu kéo từng điểm Waypoint theo chỉ số (2 bytes — chuẩn MAVLink MISSION_REQUEST_INT / INAV MSP_WP)
typedef struct __attribute__((packed)) {
    uint8_t msgType;            // MISSION_REQUEST = 15
    uint8_t wpIndex;            // Chỉ số điểm cần đọc (0 .. totalWps - 1)
} MissionRequestPacket;

// Gói 5: Drone phát ngược 1 điểm Waypoint về GCS (25 bytes - Chuẩn WGS-84)
typedef struct __attribute__((packed)) {
    uint8_t msgType;            // MISSION_WP_DATA = 16
    uint8_t wpIndex;            // Index của điểm này
    uint8_t totalWps;           // Tổng số điểm
    uint8_t action;             // Hành vi
    int32_t lat_e7;             // Vĩ độ WGS-84 tuyệt đối (* 1e7)
    int32_t lon_e7;             // Kinh độ WGS-84 tuyệt đối (* 1e7)
    float   alt_m;              // Độ cao
    float   stayTime_s;
    float   acceptanceRadius_m;
    uint8_t isLast;             // 1 nếu là điểm cuối cùng
} MissionWpDataPacket;

class EspNowManager {
public:
    EspNowManager();
    bool begin(DeviceRole role, const uint8_t* peerMac = nullptr);
    bool sendTelemetry(TelemetryPacket &data);
    bool sendPingPacket(TelemetryPacket &data); // Gửi PING trực tiếp không rút hàng đợi _msgQueue
    bool sendPidPacket(PidPacket &data); // Thêm hàm gửi gói PID
    bool sendCommandPacket(CommandPacket &data);
    bool sendGpsPacket(GpsPacket &data); // Thêm hàm gửi gói GPS
    bool sendParamData(ParamDataPacket &data); // Gửi một tham số về GCS
    bool sendImuRawPacket(ImuRawPacket &data); // Gửi gói tin thô IMU về GCS
    bool sendCh6TunePacket(Ch6TunePacket &data); // Gửi cấu hình Tune CH6
    bool sendMissionClear(MissionClearPacket &data); // GCS -> Drone: Xóa sạch WP
    bool sendMissionWpPacket(MissionWpPacket &data); // GCS -> Drone: Nạp 1 WP
    bool sendMissionAck(MissionAckPacket &data);     // Drone -> GCS: Xác nhận nạp WP
    bool sendMissionRequest(MissionRequestPacket &data); // GCS -> Drone: Yêu cầu đọc WP
    bool sendMissionWpData(MissionWpDataPacket &data);   // Drone -> GCS: Trả 1 WP về GCS
    bool isLinked();
    
    // Hàm gửi tin nhắn không dây lên GCS (sử dụng như printf)
    void sendGCSMessage(uint8_t severity, const char* format, ...);

    // Chuyển đổi giữa chế độ khởi động (Boot) và chế độ bay (Runtime)
    void setBootMode(bool isBooting) { _isBootMode = isBooting; }
    bool isBootMode() const { return _isBootMode; }

private:
    volatile bool _isBootMode;
    DeviceRole _myRole;
    uint8_t _peerMac[6];
    bool _hasPeer;
    bool addPeer(const uint8_t* mac);
    static EspNowManager* _instance;
    
    // Hàng đợi tin nhắn FreeRTOS Queue an toàn đa luồng (MPSC) giữa Core 0 và Core 1
    #define MSG_QUEUE_MAX 16
    typedef struct {
        uint8_t severity;
        char text[48];
    } QueuedMessage;

    QueueHandle_t _msgQueue;
    uint8_t _currentMsgId;
    uint8_t _currentMsgSendCount;
    QueuedMessage _lastSentMsg;
    
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    static void onDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status);
    static void onDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len);
#else
    static void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
    static void onDataRecv(const uint8_t *mac_addr, const uint8_t *data, int len);
#endif
};

extern EspNowManager espNetwork;
#endif