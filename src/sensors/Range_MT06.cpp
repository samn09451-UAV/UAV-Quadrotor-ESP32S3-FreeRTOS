#include "Range_MT06.h"

Range_MT06 rangeMT06;

Range_MT06::Range_MT06() {
    _distance_m         = 0.0f;
    _strength           = 0;
    _tof_status         = 0;
    _is_valid           = false;
    _last_packet_ms     = 0;
    _total_packets      = 0;
    _packet_counter     = 0;
    _packet_rate_hz     = 0.0f;
    _last_rate_check_ms = 0;
    _active_pin         = 1;
    _pin1               = 1;
    _pin2               = 2;
    _baudrate           = 115200;
    _last_pin_swap_ms   = 0;
    _last3Distances_m[0] = 0.0f;
    _last3Distances_m[1] = 0.0f;
    _last3Distances_m[2] = 0.0f;
    _medianWriteIndex    = 0;
    _medianSampleCount   = 0;

    memset(&_msg1, 0, sizeof(_msg1));
    memset(&_msg2, 0, sizeof(_msg2));
}

bool Range_MT06::init(int pin1, int pin2, uint32_t baudrate) {
    _pin1     = pin1;
    _pin2     = pin2;
    _baudrate = baudrate;

    pinMode(pin1, INPUT_PULLUP);
    pinMode(pin2, INPUT_PULLUP);

    // Tự động nhận diện chân có tín hiệu xung MT-06 (115200 baud) trong 250ms
    // (Đủ thời gian cho cảm biến MT-06 khởi động hoàn tất sau khi cắm pin)
    int activePin = pin1;
    uint32_t startCheck = millis();
    int trans1 = 0, trans2 = 0;
    int last1 = digitalRead(pin1);
    int last2 = digitalRead(pin2);

    while (millis() - startCheck < 250) {
        int s1 = digitalRead(pin1);
        int s2 = digitalRead(pin2);
        if (s1 != last1) { trans1++; last1 = s1; }
        if (s2 != last2) { trans2++; last2 = s2; }
        delayMicroseconds(50);
    }

    if (trans2 > trans1) {
        activePin = pin2;
    } else {
        activePin = pin1;
    }
    _active_pin       = activePin;
    _last_pin_swap_ms = millis();

    Serial0.setRxBufferSize(2048);

    // Passive Listen (txPin = -1): Triệt tiêu 100% nguồn ký sinh Phantom Power
    // Dùng Serial0 (UART0) độc lập hoàn toàn với Serial1 (RC CRSF) và Serial2 (GPS)
    Serial0.begin(baudrate, SERIAL_8N1, activePin, -1);

    return true;
}

bool Range_MT06::checkSum(MicolinkMsg_t* msg) {
    uint8_t sum = msg->head + msg->dev_id + msg->sys_id + msg->msg_id + msg->seq + msg->len;
    for (uint8_t i = 0; i < msg->len; i++) {
        sum += msg->payload[i];
    }
    return (sum == msg->checksum);
}

bool Range_MT06::parseChar(MicolinkMsg_t* msg, uint8_t data) {
    switch (msg->status) {
        case 0:
            if (data == MICOLINK_MSG_HEAD) {
                msg->head = data;
                msg->status = 1;
            }
            break;
        case 1:
            msg->dev_id = data;
            msg->status = 2;
            break;
        case 2:
            msg->sys_id = data;
            msg->status = 3;
            break;
        case 3:
            msg->msg_id = data;
            msg->status = 4;
            break;
        case 4:
            msg->seq = data;
            msg->status = 5;
            break;
        case 5:
            msg->len = data;
            if (msg->len == 0) {
                msg->status = 7;
            } else if (msg->len > MICOLINK_MAX_PAYLOAD_LEN) {
                msg->status = 0;
            } else {
                msg->payload_cnt = 0;
                msg->status = 6;
            }
            break;
        case 6:
            msg->payload[msg->payload_cnt++] = data;
            if (msg->payload_cnt >= msg->len) {
                msg->status = 7;
            }
            break;
        case 7:
            msg->checksum = data;
            msg->status = 0;
            if (checkSum(msg)) {
                return true;
            }
            break;
        default:
            msg->status = 0;
            msg->payload_cnt = 0;
            break;
    }
    return false;
}

void Range_MT06::update() {
    // 1. Quét đọc cổng Serial0 (UART0)
    while (Serial0.available()) {
        uint8_t c = Serial0.read();
        if (parseChar(&_msg1, c)) {
            if (_msg1.msg_id == MICOLINK_MSG_ID_RANGE_SENSOR) {
                MicolinkPayloadRange_t payload;
                memcpy(&payload, _msg1.payload, sizeof(payload));

                // Khoảng cách hợp lệ từ 20mm (2cm) đến 6000mm (6.0m) và không bị báo Out-of-range (status == 2)
                if (payload.distance >= 20 && payload.distance <= 6000 && payload.tof_status != 2) {
                    float rawDistance_m = (float)payload.distance / 1000.0f;

                    // Lọc trung vị 3 mẫu (Median-3):
                    // Lưu 3 lần đo gần nhất và chọn giá trị đứng giữa để tự động loại bỏ gai chói nắng đơn lẻ
                    _last3Distances_m[_medianWriteIndex] = rawDistance_m;
                    _medianWriteIndex = (_medianWriteIndex + 1) % 3;
                    if (_medianSampleCount < 3) _medianSampleCount++;

                    if (_medianSampleCount == 3) {
                        float d0 = _last3Distances_m[0];
                        float d1 = _last3Distances_m[1];
                        float d2 = _last3Distances_m[2];
                        _distance_m = fmaxf(fminf(d0, d1), fminf(fmaxf(d0, d1), d2));
                    } else {
                        _distance_m = rawDistance_m;
                    }

                    _is_valid       = true;
                    _last_packet_ms = millis(); // Chỉ cập nhật mốc thời gian khi gói tin hợp lệ
                } else {
                    _is_valid = false;
                }
                _strength       = payload.strength;
                _tof_status     = payload.tof_status;
                _total_packets++;
                _packet_counter++;
            }
        }
    }

    // 3. Watchdog Fail-safe: Quá 150ms không có gói tin mới -> mất kết nối Lidar
    uint32_t now = millis();
    if (now - _last_packet_ms > 150) {
        _is_valid = false;
    }

    // Tự động đảo chân RX dự phòng nếu lúc cắm pin MT-06 khởi động trễ nên chưa nhận được gói nào
    if (_total_packets == 0 && _pin1 != _pin2 && (now - _last_pin_swap_ms >= 1500)) {
        _last_pin_swap_ms = now;
        _active_pin = (_active_pin == _pin1) ? _pin2 : _pin1;
        Serial0.end();
        Serial0.setRxBufferSize(2048);
        Serial0.begin(_baudrate, SERIAL_8N1, _active_pin, -1);
    }

    // 4. Tính toán tần số nhận gói tin (Hz) mỗi 500ms
    if (now - _last_rate_check_ms >= 500) {
        _packet_rate_hz = (float)_packet_counter * 1000.0f / (float)(now - _last_rate_check_ms);
        _packet_counter = 0;
        _last_rate_check_ms = now;
    }
}
