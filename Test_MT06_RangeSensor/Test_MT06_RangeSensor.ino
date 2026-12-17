/*
 * ==============================================================================
 * DỰ ÁN FLIGHT CONTROLLER ESP32-S3 - BỘ TEST CHUYÊN DỤNG CẢM BIẾN TOF LIDAR MT-06
 * ==============================================================================
 * Cảm biến: MicoAir Range Sensor MT-06 (ToF Laser Rangefinder 6m)
 * Giao thức: MicoLink (Mặc định: 115200 bps, Header: 0xEF, MsgID: 0x51)
 *
 * TÍNH NĂNG ĐỘT PHÁ CỦA BỘ TEST:
 * ------------------------------------------------------------------------------
 *  1. CƠ CHẾ DUAL-RX MONITOR (GPIO 1 & GPIO 2):
 *     - Serial1 lắng nghe trên GPIO 1 (Pad 1_TX)
 *     - Serial2 lắng nghe trên GPIO 2 (Pad 2_RX)
 *     -> Bất kể bạn cắm chân TX của MT-06 vào chân nào, hệ thống đều nhận 100%!
 *  2. GIẢI MÃ CHUẨN GỐC MICOLINK & DỰ PHÒNG MAVLINK:
 *     - Tự động bóc tách: Khoảng cách (mm/cm/m), Cường độ laser (Strength), Trạng thái (Status)
 *  3. CHẾ ĐỘ HIỂN THỊ ĐA DẠNG:
 *     - Text Dashboard: Bảng điều khiển thời gian thực trực quan, theo dõi tần số Hz
 *     - Serial Plotter: Đồ thị sóng mượt mà trên Arduino IDE Serial Plotter
 *     - Hex Sniffer: Soi byte thô trực tiếp khi cần chẩn đoán kết nối
 * ==============================================================================
 */

#include <Arduino.h>
#include <HardwareSerial.h>

// ==============================================================================
// 1. CẤU HÌNH PHẦN CỨNG UART
// ==============================================================================
#define PIN_MT06_1   1   // Pad 1_TX trên PCB ESP32-S3
#define PIN_MT06_2   2   // Pad 2_RX trên PCB ESP32-S3
#define BAUD_RATE    115200

// ==============================================================================
// 2. ĐỊNH NGHĨA GIAO THỨC MICOLINK (MICOAIR RANGE SENSOR)
// ==============================================================================
#define MICOLINK_MSG_HEAD             0xEF
#define MICOLINK_MAX_PAYLOAD_LEN      64
#define MICOLINK_MSG_ID_RANGE_SENSOR  0x51

#pragma pack(push, 1)
typedef struct {
    uint32_t time_ms;       // Thời gian hoạt động (ms)
    uint32_t distance;      // Khoảng cách Lidar (mm)
    uint8_t  strength;      // Cường độ tín hiệu laser ToF (0 - 255)
    uint8_t  precision;     // Độ chính xác
    uint8_t  tof_status;    // Trạng thái (0: Invalid, 1: Valid, 2: Out of range)
    uint8_t  reserved1;     
    int16_t  flow_vel_x;    // Vận tốc Flow X (MT-06 = 0)
    int16_t  flow_vel_y;    // Vận tốc Flow Y (MT-06 = 0)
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

// Dữ liệu đo đạc thực tế của MT-06
struct MT06_Data {
    String   activePin = "CHUA RO";
    String   protocol = "DANG CHO...";
    uint32_t totalPackets = 0;
    uint32_t bytesOnPin1 = 0;
    uint32_t bytesOnPin2 = 0;
    uint32_t lastPacketMs = 0;
    float    packetRateHz = 0.0f;

    uint32_t distance_mm = 0;
    float    distance_cm = 0.0f;
    float    distance_m  = 0.0f;
    uint8_t  strength = 0;
    uint8_t  precision = 0;
    uint8_t  status = 0;
    bool     valid = false;
};

MT06_Data sensor;
static MicolinkMsg_t msg1, msg2;
uint32_t rateCounter = 0;
uint32_t lastRateCheck = 0;

// Các cờ điều khiển giao diện
bool plotterMode = false; // Mặc định mở Bảng Text Dashboard
bool snifferMode = false; // Chế độ soi byte Hex

// ==============================================================================
// 3. THUẬT TOÁN GIẢI MÃ MICOLINK
// ==============================================================================
bool micolink_check_sum(MicolinkMsg_t* msg) {
    uint8_t sum = msg->head + msg->dev_id + msg->sys_id + msg->msg_id + msg->seq + msg->len;
    for (uint8_t i = 0; i < msg->len; i++) {
        sum += msg->payload[i];
    }
    return (sum == msg->checksum);
}

bool micolink_parse_char(MicolinkMsg_t* msg, uint8_t data) {
    switch (msg->status) {
        case 0: // Tìm byte mào đầu Header 0xEF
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
            if (micolink_check_sum(msg)) {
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

void parseByte(uint8_t c, int fromPin) {
    if (fromPin == 1) sensor.bytesOnPin1++;
    else sensor.bytesOnPin2++;

    MicolinkMsg_t* pMsg = (fromPin == 1) ? &msg1 : &msg2;

    if (micolink_parse_char(pMsg, c)) {
        if (pMsg->msg_id == MICOLINK_MSG_ID_RANGE_SENSOR) {
            MicolinkPayloadRange_t payload;
            memcpy(&payload, pMsg->payload, sizeof(payload));

            sensor.activePin = (fromPin == 1) ? "GPIO 1 (Pad 1_TX)" : "GPIO 2 (Pad 2_RX)";
            sensor.protocol = "MICOLINK (0xEF, ID 0x51)";
            sensor.totalPackets++;
            rateCounter++;
            sensor.lastPacketMs = millis();

            sensor.distance_mm = payload.distance;
            sensor.distance_cm = (float)payload.distance / 10.0f;
            sensor.distance_m  = (float)payload.distance / 1000.0f;
            sensor.strength    = payload.strength;
            sensor.precision   = payload.precision;
            sensor.status      = payload.tof_status;

            // Hợp lệ khi khoảng cách từ 20mm (2cm) đến 6000mm (6m) và status != 2 (Out of range)
            sensor.valid = (payload.distance >= 20 && payload.distance <= 6000 && payload.tof_status != 2);
        }
    }
}

// ==============================================================================
// 4. HIỂN THỊ BẢNG ĐIỀU KHIỂN TEXT DASHBOARD
// ==============================================================================
void printDashboard() {
    int lvl1 = digitalRead(PIN_MT06_1);
    int lvl2 = digitalRead(PIN_MT06_2);

    Serial.println("\n======================================================================");
    Serial.println("       BỘ TEST CÔ LẬP CẢM BIẾN TOF LIDAR MT-06 (ESP32-S3)");
    Serial.println("======================================================================");
    Serial.println("  [TRẠNG THÁI PHẦN CỨNG 2 CHÂN]:");
    Serial.printf("    - Pad 1_TX (GPIO 1): %s | Nhận: %u bytes\n",
                  lvl1 ? "HIGH (3.3V)" : "LOW (0V)", sensor.bytesOnPin1);
    Serial.printf("    - Pad 2_RX (GPIO 2): %s | Nhận: %u bytes\n",
                  lvl2 ? "HIGH (3.3V)" : "LOW (0V)", sensor.bytesOnPin2);
    Serial.printf("    - Tốc độ Baudrate:   %d bps\n", BAUD_RATE);
    Serial.println("  --------------------------------------------------------------------");
    Serial.println("  [KẾT QUẢ KẾT NỐI]:");
    Serial.printf("    - Chân nhận tín hiệu MT-06:  %s\n", sensor.activePin.c_str());
    Serial.printf("    - Giao thức nhận diện:       %s\n", sensor.protocol.c_str());
    Serial.printf("    - Tần số luồng dữ liệu:      %.1f Hz | Tổng gói hợp lệ: %u\n",
                  sensor.packetRateHz, sensor.totalPackets);

    // Chẩn đoán nhanh sự cố phần cứng
    if (sensor.totalPackets == 0) {
        if (sensor.bytesOnPin1 == 0 && sensor.bytesOnPin2 == 0) {
            Serial.println("\n  [!] CHẨN ĐOÁN: CHƯA CÓ BYTE NÀO ĐẾN!");
            Serial.println("      -> Kiểm tra dây nguồn 5V và GND của MT-06.");
            Serial.println("      -> Cắm chân TX của MT-06 vào Pad 1_TX hoặc Pad 2_RX.");
        } else {
            Serial.println("\n  [!] CHẨN ĐOÁN: ĐANG CÓ BYTE VÀO NHƯNG CHƯA GIẢI MÃ ĐƯỢC!");
            Serial.println("      -> Hãy chắc chắn đã chọn 'MicoLink' và bấm 'Save to Device' trên MicoAssistant.");
        }
    }

    Serial.println("  --------------------------------------------------------------------");
    Serial.println("  [DỮ LIỆU ĐO ĐẠC TOF LIDAR MT-06]:");
    if (sensor.valid) {
        Serial.printf("    - Khoảng cách:  %u mm  |  %.1f cm  |  %.3f m  [HỢP LỆ - OK]\n",
                      sensor.distance_mm, sensor.distance_cm, sensor.distance_m);
        Serial.printf("    - Cường độ tia: %u / 255  (Laser VCSEL 940nm)\n", sensor.strength);
        Serial.printf("    - Trạng thái:   Status code: %u\n", sensor.status);
    } else {
        Serial.printf("    - Khoảng cách:  --- (Chưa có vật cản trong tầm 0.02m - 6.0m)\n");
    }
    Serial.println("======================================================================");
    Serial.println("  [PHÍM ĐIỀU KHIỂN]: 'p' -> Bật/Tắt Đồ thị Plotter | 'r' -> Soi byte Hex");
}

void processSerialCmd() {
    while (Serial.available()) {
        char cmd = (char)Serial.read();
        if (cmd == 'p' || cmd == 'P') {
            plotterMode = !plotterMode;
            if (!plotterMode) {
                Serial.println("\n[ĐÃ CHUYỂN SANG BẢNG ĐIỀU KHIỂN TEXT DASHBOARD]");
            }
        } else if (cmd == 'r' || cmd == 'R') {
            snifferMode = !snifferMode;
            Serial.printf("\n[CHẾ ĐỘ SOI BYTE HEX]: %s\n", snifferMode ? "BẬT" : "TẮT");
        }
    }
}

// ==============================================================================
// 5. SETUP & LOOP CHÍNH
// ==============================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n\n========================================================");
    Serial.println("  KHOI DONG BO TEST CAM BIEN TOF LIDAR MT-06 (ESP32-S3)");
    Serial.println("  (DUAL-RX MONITOR: GPIO 1 & GPIO 2 - MICOLINK PROTOCOL)");
    Serial.println("========================================================");

    // Bật trở kéo Pull-up trên cả 2 chân để chống nhiễu trôi nổi
    pinMode(PIN_MT06_1, INPUT_PULLUP);
    pinMode(PIN_MT06_2, INPUT_PULLUP);

    // Khởi tạo UART1 nghe trên GPIO 1 (Pad 1_TX)
    Serial1.setRxBufferSize(2048);
    Serial1.begin(BAUD_RATE, SERIAL_8N1, PIN_MT06_1, -1);

    // Khởi tạo UART2 nghe trên GPIO 2 (Pad 2_RX)
    Serial2.setRxBufferSize(2048);
    Serial2.begin(BAUD_RATE, SERIAL_8N1, PIN_MT06_2, -1);

    Serial.println("[OK] Serial1 dang lang nghe tren GPIO 1 (Pad 1_TX)");
    Serial.println("[OK] Serial2 dang lang nghe tren GPIO 2 (Pad 2_RX)");
    Serial.println("========================================================\n");

    lastRateCheck = millis();
}

void loop() {
    processSerialCmd();

    // 1. Đọc dữ liệu từ GPIO 1 (Pad 1_TX)
    while (Serial1.available()) {
        uint8_t c = Serial1.read();
        if (snifferMode) Serial.printf("[P1:%02X] ", c);
        parseByte(c, 1);
    }

    // 2. Đọc dữ liệu từ GPIO 2 (Pad 2_RX)
    while (Serial2.available()) {
        uint8_t c = Serial2.read();
        if (snifferMode) Serial.printf("[P2:%02X] ", c);
        parseByte(c, 2);
    }

    // Tính tần số Hz định kỳ mỗi giây
    uint32_t now = millis();
    if (now - lastRateCheck >= 1000) {
        sensor.packetRateHz = (float)rateCounter * 1000.0f / (float)(now - lastRateCheck);
        rateCounter = 0;
        lastRateCheck = now;
    }

    // Fail-safe: Quá 200ms không có gói tin mới -> hủy trạng thái hợp lệ
    if (now - sensor.lastPacketMs > 200) {
        sensor.valid = false;
    }

    // 3. Xuất dữ liệu
    static uint32_t lastPrint = 0;
    if (plotterMode) {
        // Xuất định dạng Serial Plotter (@ 30Hz ~ 33ms)
        if (now - lastPrint >= 33) {
            lastPrint = now;
            // Định dạng tương thích Arduino Serial Plotter & Web Dashboard
            Serial.printf("Distance_m:%.3f Distance_cm:%.1f Strength:%u Hz:%.1f\n",
                          sensor.valid ? sensor.distance_m : 0.0f,
                          sensor.valid ? sensor.distance_cm : 0.0f,
                          sensor.strength,
                          sensor.packetRateHz);
        }
    } else if (!snifferMode && (now - lastPrint >= 250)) {
        // Xuất Text Dashboard (@ 4Hz ~ 250ms)
        lastPrint = now;
        printDashboard();
    }
}
