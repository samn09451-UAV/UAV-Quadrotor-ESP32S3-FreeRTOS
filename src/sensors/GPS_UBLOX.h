#ifndef GPS_UBLOX_H
#define GPS_UBLOX_H

#include <Arduino.h>

// =============================================================================
// DRIVER GPS U-BLOX M10 / M8N — ƯU TIÊN NHỊ PHÂN UBX-NAV-PVT (10HZ, >30 SATS)
// =============================================================================
// - Tự động dò 3 trạng thái ở baudrate mục tiêu (115200):
//     1. Đã chạy UBX-NAV-PVT -> chỉ làm tươi 10Hz + AIR4 (giữ Hot-Start)
//     2. Đang chạy NMEA      -> giữ nguyên 115200, gửi thẳng lệnh bật UBX & tắt NMEA
//     3. Im lặng (sai baud)  -> nâng từ 38400 -> 115200 (chỉ thử 9600 nếu 38400 vẫn im)
// - Hỗ trợ tự cấu hình lại lúc rảnh dưới đất (retryUbxConfig) nếu khởi động bị trượt.
// - Cung cấp cờ isUbxLocked() để Kalman XY biết vận tốc Doppler (velN/velE) có thật hay không.
// =============================================================================
class GPS_UBLOX {
public:
    enum UbxState : uint8_t {
        WAIT_SYNC1,
        WAIT_SYNC2,
        WAIT_CLASS,
        WAIT_ID,
        WAIT_LEN1,
        WAIT_LEN2,
        READ_PAYLOAD,
        WAIT_CKA,
        WAIT_CKB
    };

    // Kết quả lắng nghe thử trên cổng UART GPS
    enum ProbeResult : uint8_t {
        PROBE_SILENT  = 0, // Không thấy gói hợp lệ (sai baudrate hoặc đứt dây RX)
        PROBE_NMEA_OK = 1, // Đúng baudrate nhưng GPS đang xuất NMEA text (trần 12 sats)
        PROBE_UBX_OK  = 2  // Đúng baudrate và đã nhận gói nhị phân UBX-NAV-PVT chuẩn!
    };

    GPS_UBLOX();

    // Khởi tạo Serial2 (bộ đệm RX 2048B), tự dò baudrate và ép khóa UBX-NAV-PVT 10Hz
    void begin(HardwareSerial &serial, unsigned long baudrate, int rxPin, int txPin);

    // Đọc cạn bộ đệm UART, giải mã UBX-NAV-PVT (ưu tiên tuyệt đối) hoặc NMEA dự phòng
    bool read();

    // Gửi trọn bộ cấu hình M10: tắt GLONASS (đợi 400ms), bật UBX, tắt NMEA, 10Hz, AIR4
    void sendUbxConfigCommands();

    // Gọi định kỳ khi ĐANG DISARM nếu GPS vẫn chưa khóa được UBX (tự hồi phục không cần khởi động lại)
    bool retryUbxConfig();

    // Kiểm tra GPS đã khóa chế độ nhị phân UBX-NAV-PVT hay chưa:
    //   true  = đang đọc UBX-NAV-PVT (đủ >30 vệ tinh, có vận tốc Doppler velN/velE thật, hAcc thật)
    //   false = đang rơi về NMEA dự phòng (chỉ tối đa 12 sats, KHÔNG có velN/velE Doppler)
    bool isUbxLocked() const { return _ubxLocked; }

    // Kiểm tra có nhận được gói NMEA nào kể từ lúc khởi động hay không (phục vụ chẩn đoán đứt dây TX)
    bool hasSeenNmea() const { return _nmeaSeen; }

    // Thời gian (ms) kể từ lần nhận được gói vị trí hợp lệ gần nhất
    uint32_t msSinceLastPacket() const { return millis() - _lastValidMs; }

    // --- CÁC HÀM GETTER CHUẨN SI ---
    double  getLatitude()    const { return _latitude; }
    double  getLongitude()   const { return _longitude; }
    float   getAltitudeMSL() const { return _altitudeMSL; }
    float   getSpeed()       const { return _speed; }
    float   getHDOP()        const { return _hdop; }
    float   getHAcc()        const { return _hAcc; }
    uint8_t getNumSV()       const { return _numSV; }
    uint8_t getFixType()     const { return _gpsFix; }
    float   getVelN()        const { return _velN; }
    float   getVelE()        const { return _velE; }
    float   getVelD()        const { return _velD; }

private:
    HardwareSerial* _serial;
    UbxState _state;
    uint8_t  _msgClass;
    uint8_t  _msgId;
    uint16_t _payloadLen;
    uint16_t _payloadIdx;
    uint8_t  _payload[128];
    uint8_t  _ckA, _ckB;
    uint8_t  _rcvCkA, _rcvCkB;

    // Dữ liệu điều hướng hiện tại
    double   _latitude;
    double   _longitude;
    float    _altitudeMSL;
    float    _speed;
    float    _hdop;
    float    _hAcc;
    uint8_t  _numSV;
    uint8_t  _gpsFix;
    float    _velN;
    float    _velE;
    float    _velD;

    uint32_t      _lastValidMs;
    unsigned long _targetBaud;
    int           _rxPin;
    int           _txPin;

    // Bộ đệm giải mã NMEA dự phòng & cờ trạng thái giao thức
    char    _nmeaBuf[120];
    uint8_t _nmeaIdx;
    bool    _ubxLocked;
    bool    _nmeaSeen;

    // Các hàm nội bộ gọn gàng, dễ đọc
    void        resetParser();
    void        openSerial(uint32_t baud);
    void        flushRxBuffer();
    void        sendUbxValset(uint32_t keyId, uint32_t value, uint8_t valSize);
    void        sendBaudSwitchToTarget(uint32_t fromBaud);
    void        applyRuntimeConfig();
    ProbeResult probeTraffic(uint32_t timeoutMs);

    bool   verifyNmeaChecksum(const char* line) const;
    bool   parseNmeaLine(char* line);
    double convertNmeaCoord(const char* val, const char* dir);
};

extern GPS_UBLOX gps;

#endif // GPS_UBLOX_H
