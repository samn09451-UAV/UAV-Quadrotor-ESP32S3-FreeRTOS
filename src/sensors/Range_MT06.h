#ifndef RANGE_MT06_H
#define RANGE_MT06_H

#include <Arduino.h>
#include <HardwareSerial.h>

// Định nghĩa giao thức MicoLink chuẩn gốc MicoAir Range Sensor MT-06
#define MICOLINK_MSG_HEAD             0xEF
#define MICOLINK_MAX_PAYLOAD_LEN      64
#define MICOLINK_MSG_ID_RANGE_SENSOR  0x51

#pragma pack(push, 1)
typedef struct {
    uint32_t time_ms;       // Thời gian hoạt động của cảm biến (ms)
    uint32_t distance;      // Khoảng cách thô (mm)
    uint8_t  strength;      // Cường độ tín hiệu phản xạ (0 - 255)
    uint8_t  precision;     // Độ chính xác
    uint8_t  tof_status;    // Trạng thái (0: Invalid, 1: Valid, 2: Out of range)
    uint8_t  reserved1;     
    int16_t  flow_vel_x;    // Vận tốc Optical Flow X (MT-06 = 0)
    int16_t  flow_vel_y;    // Vận tốc Optical Flow Y (MT-06 = 0)
    uint8_t  flow_quality;  // Chất lượng Flow (MT-06 = 0)
    uint8_t  flow_status;   // Trạng thái Flow (MT-06 = 0)
    uint16_t reserved2;     
} MicolinkPayloadRange_t;
#pragma pack(pop)

typedef struct {
    uint8_t head;
    uint8_t dev_id;
    uint8_t sys_id;
    uint8_t msg_id;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[MICOLINK_MAX_PAYLOAD_LEN];
    uint8_t checksum;
    
    uint8_t status;
    uint8_t payload_cnt;
} MicolinkMsg_t;

class Range_MT06 {
private:
    MicolinkMsg_t _msg1;
    MicolinkMsg_t _msg2;

    float    _distance_m;
    uint8_t  _strength;
    uint8_t  _tof_status;
    bool     _is_valid;
    uint32_t _last_packet_ms;
    uint32_t _total_packets;
    uint32_t _packet_counter;
    float    _packet_rate_hz;
    uint32_t _last_rate_check_ms;
    int      _active_pin;
    int      _pin1;
    int      _pin2;
    uint32_t _baudrate;
    uint32_t _last_pin_swap_ms;

    // Bộ lọc trung vị 3 mẫu (Median-3): lưu 3 lần đo gần nhất và lấy giá trị ở giữa
    // để tự động loại bỏ các gai nhiễu đơn lẻ (1 khung hình) khi tia laser bị chói nắng
    float    _last3Distances_m[3]; // 3 mẫu khoảng cách hợp lệ gần nhất (mét)
    uint8_t  _medianWriteIndex;    // Vị trí ghi xoay vòng trong mảng (0 -> 1 -> 2 -> 0)
    uint8_t  _medianSampleCount;   // Số mẫu đã thu thập được (chỉ lọc khi đủ 3 mẫu)

    bool checkSum(MicolinkMsg_t* msg);
    bool parseChar(MicolinkMsg_t* msg, uint8_t data);

public:
    Range_MT06();

    // Khởi tạo UART cho MT-06 (Tự động nhận diện Pad 1_TX hay Pad 2_RX)
    bool init(int pin1 = 1, int pin2 = 2, uint32_t baudrate = 115200);

    // Đọc can bộ đệm UART (Non-blocking)
    void update();

    // Các hàm getter
    float    getDistance() const     { return _distance_m; }
    uint8_t  getStrength() const     { return _strength; }
    uint8_t  getStatus() const       { return _tof_status; }
    bool     isValid() const         { return _is_valid; }
    float    getRateHz() const       { return _packet_rate_hz; }
    uint32_t getLastPacketMs() const { return _last_packet_ms; }
    uint32_t getTotalPackets() const { return _total_packets; }
    int      getActivePin() const    { return _active_pin; }
};

extern Range_MT06 rangeMT06;

#endif // RANGE_MT06_H
