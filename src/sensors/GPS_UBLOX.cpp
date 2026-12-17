#include "GPS_UBLOX.h"

GPS_UBLOX gps;

static inline uint32_t readU4(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
static inline int32_t  readI4(const uint8_t *p) { int32_t v;  memcpy(&v, p, 4); return v; }
static inline uint16_t readU2(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static inline uint8_t  readU1(const uint8_t *p) { return p[0]; }

// Các mã Key ID chuẩn u-blox M10 (SPG 5.10) dùng với UBX-CFG-VALSET (Class 0x06, ID 0x8A)
namespace UbxKey {
    constexpr uint32_t UART1_BAUDRATE     = 0x40520001; // U4: Tốc độ UART1 (115200)
    constexpr uint32_t UART1_OUT_UBX      = 0x10740001; // L : Bật xuất giao thức UBX
    constexpr uint32_t UART1_OUT_NMEA     = 0x10740002; // L : Tắt xuất giao thức NMEA
    constexpr uint32_t SIGNAL_GLO_ENA     = 0x10310025; // L : Tắt GLONASS (giữ GPS+Galileo+BeiDou chạy 10Hz)
    constexpr uint32_t MSGOUT_NAV_PVT     = 0x20910007; // U1: Bật bản tin nhị phân UBX-NAV-PVT trên UART1
    constexpr uint32_t RATE_MEAS_MS       = 0x30210001; // U2: Chu kỳ đo (100 ms = 10 Hz)
    constexpr uint32_t RATE_NAV           = 0x30210002; // U2: Tỷ lệ tính nghiệm (1 = mọi chu kỳ)
    constexpr uint32_t NAVSPG_DYNMODEL    = 0x20110021; // E1: Mô hình động học (8 = Airborne <4G)
}

GPS_UBLOX::GPS_UBLOX()
    : _serial(nullptr), _state(WAIT_SYNC1), _msgClass(0), _msgId(0),
      _payloadLen(0), _payloadIdx(0), _ckA(0), _ckB(0), _rcvCkA(0), _rcvCkB(0),
      _latitude(0.0), _longitude(0.0), _altitudeMSL(0.0f), _speed(0.0f),
      _hdop(99.0f), _hAcc(99.0f), _numSV(0), _gpsFix(0),
      _velN(0.0f), _velE(0.0f), _velD(0.0f),
      _lastValidMs(0), _targetBaud(115200), _rxPin(0), _txPin(0),
      _nmeaIdx(0), _ubxLocked(false), _nmeaSeen(false) {
    memset(_payload, 0, sizeof(_payload));
    memset(_nmeaBuf, 0, sizeof(_nmeaBuf));
}

void GPS_UBLOX::resetParser() {
    _state = WAIT_SYNC1;
}

// =============================================================================
// MỞ LẠI CỔNG SERIAL2 VỚI BỘ ĐỆM RX 2048 BYTES (CHỐNG TRÀN 256B MẶC ĐỊNH)
// =============================================================================
// Lưu ý của ESP32 Arduino Core: bắt buộc gọi end() trước setRxBufferSize(2048)
// rồi mới begin() thì bộ đệm 2048B mới thực sự có hiệu lực.
// =============================================================================
void GPS_UBLOX::openSerial(uint32_t baud) {
    if (!_serial) return;
    _serial->end();
    delay(20);
    _serial->setRxBufferSize(2048);
    _serial->begin(baud, SERIAL_8N1, _rxPin, _txPin);
    delay(40);
}

void GPS_UBLOX::flushRxBuffer() {
    if (!_serial) return;
    while (_serial->available() > 0) {
        _serial->read();
    }
}

// =============================================================================
// GỬI 1 CẶP KEY-VALUE ĐỘC LẬP QUA UBX-CFG-VALSET (RAM + BBR, LAYERS = 0x03)
// =============================================================================
// Gửi rời từng key để cô lập lỗi (tránh Atomic NAK chết chùm) và lưu vào RAM+BBR.
// =============================================================================
void GPS_UBLOX::sendUbxValset(uint32_t keyId, uint32_t value, uint8_t valSize) {
    if (!_serial || (valSize != 1 && valSize != 2 && valSize != 4)) return;

    uint8_t frame[20];
    const uint16_t payloadLen = (uint16_t)(4 + 4 + valSize);
    const size_t   totalLen   = 6 + payloadLen + 2;

    // Header UBX chuẩn: Sync (0xB5 0x62) + Class CFG (0x06) + ID VALSET (0x8A) + Length
    frame[0] = 0xB5;
    frame[1] = 0x62;
    frame[2] = 0x06;
    frame[3] = 0x8A;
    frame[4] = (uint8_t)(payloadLen & 0xFF);
    frame[5] = (uint8_t)((payloadLen >> 8) & 0xFF);

    // Header VALSET: Version=0, Layers=0x03 (RAM + BBR), 2 byte Reserved
    frame[6] = 0x00;
    frame[7] = 0x03;
    frame[8] = 0x00;
    frame[9] = 0x00;

    // Key ID 32-bit (Little-Endian)
    frame[10] = (uint8_t)(keyId & 0xFF);
    frame[11] = (uint8_t)((keyId >> 8) & 0xFF);
    frame[12] = (uint8_t)((keyId >> 16) & 0xFF);
    frame[13] = (uint8_t)((keyId >> 24) & 0xFF);

    // Giá trị 1, 2 hoặc 4 bytes (Little-Endian)
    for (uint8_t i = 0; i < valSize; i++) {
        frame[14 + i] = (uint8_t)((value >> (8 * i)) & 0xFF);
    }

    // Tự động tính Checksum Fletcher-8 từ Class đến hết Payload
    uint8_t ckA = 0, ckB = 0;
    for (size_t i = 2; i < totalLen - 2; i++) {
        ckA += frame[i];
        ckB += ckA;
    }
    frame[totalLen - 2] = ckA;
    frame[totalLen - 1] = ckB;

    _serial->write(frame, totalLen);
    _serial->flush();
    delay(20); // Nghỉ ngắn để chip u-blox xử lý xong trước lệnh kế tiếp
}

// =============================================================================
// LẮNG NGHE THỬ 3 TRẠNG THÁI: UBX_OK / NMEA_OK / SILENT
// =============================================================================
// - Nếu GPS đang chạy UBX 10Hz: thoát sớm ngay sau ~100ms (PROBE_UBX_OK).
// - Nếu GPS đang chạy NMEA 1Hz: đợi tối đa 1200ms để bắt trọn 1 câu NMEA hợp lệ
//   rồi trả về PROBE_NMEA_OK (biết chắc đã ĐÚNG baudrate, không cần nhảy 38400/9600!).
// - Nếu sai baudrate hoặc đứt dây: trả về PROBE_SILENT.
// =============================================================================
GPS_UBLOX::ProbeResult GPS_UBLOX::probeTraffic(uint32_t timeoutMs) {
    _ubxLocked = false;
    _nmeaSeen  = false;
    _nmeaIdx   = 0;
    resetParser();
    flushRxBuffer();

    uint32_t t0 = millis();
    while (millis() - t0 < timeoutMs) {
        read();
        if (_ubxLocked) {
            return PROBE_UBX_OK;
        }
        // Nếu đã thấy NMEA chuẩn và đã nghe qua ít nhất 350ms mà không có UBX -> chốt đang ở NMEA
        if (_nmeaSeen && (millis() - t0 >= 350)) {
            return PROBE_NMEA_OK;
        }
        delay(5);
    }
    return _nmeaSeen ? PROBE_NMEA_OK : PROBE_SILENT;
}

// =============================================================================
// CẤU HÌNH NHẸ (KHÔNG RESET GNSS): BẬT UBX, TẮT NMEA, KHÓA 10HZ & AIR4
// =============================================================================
void GPS_UBLOX::applyRuntimeConfig() {
    if (!_serial) return;

    // Bước 1: Bắt buộc bật UBX trước rồi mới tắt NMEA (tránh GPS bị câm hoàn toàn)
    sendUbxValset(UbxKey::UART1_OUT_UBX,  1, 1);
    sendUbxValset(UbxKey::UART1_OUT_NMEA, 0, 1);

    // Bước 2: Bật gói nhị phân UBX-NAV-PVT (100B, >30 sats + vận tốc Doppler + hAcc) ở 10Hz + AIR4
    sendUbxValset(UbxKey::MSGOUT_NAV_PVT,  1,   1);
    sendUbxValset(UbxKey::RATE_MEAS_MS,    100, 2);
    sendUbxValset(UbxKey::RATE_NAV,        1,   2);
    sendUbxValset(UbxKey::NAVSPG_DYNMODEL, 8,   1);

    // Bước 3: Dự phòng cho module u-blox cũ M8N/M7 (chip M10 tự bỏ qua 2 lệnh legacy này)
    static const uint8_t cmdRateM8[] = {
        0xB5, 0x62, 0x06, 0x08, 0x06, 0x00,
        0x64, 0x00, 0x01, 0x00, 0x01, 0x00,
        0x7A, 0x12
    };
    static const uint8_t cmdPvtM8[] = {
        0xB5, 0x62, 0x06, 0x01, 0x08, 0x00,
        0x01, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
        0x18, 0xE1
    };
    _serial->write(cmdRateM8, sizeof(cmdRateM8));
    _serial->write(cmdPvtM8, sizeof(cmdPvtM8));
    _serial->flush();
    delay(20);
}

// =============================================================================
// GỬI TRỌN BỘ CẤU HÌNH ĐẦY ĐỦ CHO U-BLOX M10 (KÈM CHỜ 400MS SAU GLO_ENA)
// =============================================================================
void GPS_UBLOX::sendUbxConfigCommands() {
    if (!_serial) return;

    // QUAN TRỌNG (Datasheet u-blox M10):
    // Lệnh tắt GLONASS (CFG-SIGNAL-GLO_ENA = 0) kích hoạt khởi động lại phân hệ GNSS.
    // Phải gửi ĐẦU TIÊN và đợi đủ 400ms để chip ổn định hẳn rồi mới gửi các lệnh 10Hz/NAV-PVT
    // (nếu chỉ đợi 60ms như trước, chip sẽ nuốt toàn bộ các lệnh bật UBX phía sau!).
    sendUbxValset(UbxKey::SIGNAL_GLO_ENA, 0, 1);
    delay(400);

    // Nạp bộ cấu hình vận hành (UBX=1, NMEA=0, NAV-PVT=1, 100ms=10Hz, AIR4)
    applyRuntimeConfig();
}

// =============================================================================
// GỬI LỆNH NÂNG BAUDRATE TỪ fromBaud (38400 HOẶC 9600) LÊN _targetBaud (115200)
// =============================================================================
void GPS_UBLOX::sendBaudSwitchToTarget(uint32_t fromBaud) {
    static const uint8_t cmdBaud115200M8[] = {
        0xB5, 0x62, 0x06, 0x00, 0x14, 0x00,
        0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00,
        0x00, 0xC2, 0x01, 0x00, 0x07, 0x00, 0x03, 0x00,
        0x00, 0x00, 0x00, 0x00, 0xC0, 0x7E
    };

    openSerial(fromBaud);
    sendUbxValset(UbxKey::UART1_BAUDRATE, (uint32_t)_targetBaud, 4); // Chuẩn M10
    _serial->write(cmdBaud115200M8, sizeof(cmdBaud115200M8));        // Dự phòng M8N
    _serial->flush();
    delay(60);
}

// =============================================================================
// KHỞI TẠO GPS CHUẨN M10 (KHÔNG BẮN XUNG 9600 PHÁ KHUNG KHI ĐÃ LÊN 115200)
// =============================================================================
void GPS_UBLOX::begin(HardwareSerial &serial, unsigned long baudrate, int rxPin, int txPin) {
    _serial      = &serial;
    _targetBaud  = baudrate;
    _rxPin       = rxPin;
    _txPin       = txPin;
    _lastValidMs = millis();
    _nmeaIdx     = 0;

    // BƯỚC 1: Mở đúng 115200 với bộ đệm 2048B và nghe thử tối đa 1200ms (bắt được cả NMEA 1Hz)
    openSerial(_targetBaud);
    ProbeResult state = probeTraffic(1200);

    if (state == PROBE_UBX_OK) {
        // Đã chạy sẵn UBX-NAV-PVT ở 115200 -> chỉ làm tươi 10Hz + AIR4, giữ nguyên Hot-Start!
        applyRuntimeConfig();
    } else if (state == PROBE_NMEA_OK) {
        // Đã đúng 115200 nhưng GPS đang ở NMEA (12 sats) -> KHÔNG đổi baud, nạp thẳng lệnh chuyển sang UBX!
        sendUbxConfigCommands();
    } else {
        // Im lặng ở 115200 -> thử đánh thức từ 38400 (mặc định BZ-251 M10 khi cạn BBR)
        sendBaudSwitchToTarget(38400);
        openSerial(_targetBaud);
        state = probeTraffic(1200);

        // CHỈ thử 9600 (module M8N cũ) nếu sau khi thử 38400 mà 115200 vẫn im lặng hoàn toàn!
        // (Tuyệt đối không bắn 9600 vào chip M10 đã lên 115200 gây lỗi khung UART)
        if (state == PROBE_SILENT) {
            sendBaudSwitchToTarget(9600);
            openSerial(_targetBaud);
        }

        sendUbxConfigCommands();
    }

    // Kiểm tra lại trong 600ms xem GPS đã thực sự phát UBX-NAV-PVT hay chưa
    probeTraffic(600);
    resetParser();
}

// =============================================================================
// TỰ HỒI PHỤC KHI ĐANG DISARM NẾU GPS VẪN CHƯA KHÓA ĐƯỢC UBX-NAV-PVT
// =============================================================================
bool GPS_UBLOX::retryUbxConfig() {
    if (!_serial || _ubxLocked) return _ubxLocked;

    // Nếu đã thấy NMEA ở 115200 -> gửi lại bộ lệnh bật UBX + tắt NMEA + 10Hz ngay ở 115200
    // Nếu chưa thấy gì ở 115200 -> đẩy lại lệnh 38400 -> 115200 trước
    if (!_nmeaSeen) {
        sendBaudSwitchToTarget(38400);
        openSerial(_targetBaud);
    }

    sendUbxConfigCommands();
    return (probeTraffic(600) == PROBE_UBX_OK);
}

// =============================================================================
// GIẢI MÃ NMEA DỰ PHÒNG (CHỈ DÙNG KHI CHƯA KHÓA ĐƯỢC UBX, CÓ CHECKSUM XOR)
// =============================================================================
bool GPS_UBLOX::verifyNmeaChecksum(const char* line) const {
    if (!line || line[0] != '$') return false;
    const char* star = strchr(line, '*');
    if (!star || star[1] == '\0' || star[2] == '\0') return false;

    uint8_t calc = 0;
    for (const char* p = line + 1; p < star; ++p) {
        calc ^= (uint8_t)(*p);
    }

    auto hexVal = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    };
    int hi = hexVal(star[1]);
    int lo = hexVal(star[2]);
    if (hi < 0 || lo < 0) return false;
    return (calc == (uint8_t)((hi << 4) | lo));
}

double GPS_UBLOX::convertNmeaCoord(const char* val, const char* dir) {
    if (!val || strlen(val) < 4) return 0.0;
    double raw = atof(val);
    int deg = (int)(raw / 100.0);
    double min = raw - (deg * 100.0);
    double res = deg + (min / 60.0);
    if (dir && (dir[0] == 'S' || dir[0] == 'W')) res = -res;
    return res;
}

bool GPS_UBLOX::parseNmeaLine(char* line) {
    if (!verifyNmeaChecksum(line)) return false;

    // Tách các trường theo dấu phẩy
    char* fields[20];
    int fCount = 0;
    char* ptr = line;
    fields[fCount++] = ptr;

    while (*ptr && fCount < 20) {
        if (*ptr == ',') {
            *ptr = '\0';
            fields[fCount++] = ptr + 1;
        } else if (*ptr == '*') {
            *ptr = '\0';
            break;
        }
        ptr++;
    }

    if (fCount < 6) return false;
    _nmeaSeen = true; // Đã xác thực có dòng NMEA đúng Checksum trên đường RX

    // 1. $GNGNS / $GPGNS (Đa chòm vệ tinh, không bị trần 12 sats)
    if (strstr(fields[0], "GNS") != nullptr) {
        if (fCount >= 8) {
            int gnsSats = atoi(fields[7]);
            if (gnsSats >= 0) _numSV = (uint8_t)gnsSats;

            bool hasFix = false;
            for (char* p = fields[6]; *p; p++) {
                if (*p == 'A' || *p == 'D' || *p == 'F' || *p == 'R') {
                    hasFix = true;
                    break;
                }
            }

            if (hasFix && fCount >= 10) {
                _gpsFix      = 3;
                _latitude    = convertNmeaCoord(fields[2], fields[3]);
                _longitude   = convertNmeaCoord(fields[4], fields[5]);
                _hdop        = atof(fields[8]);
                _altitudeMSL = atof(fields[9]);
            } else {
                _gpsFix = 0;
                if (fCount >= 9) _hdop = atof(fields[8]);
            }
            _lastValidMs = millis();
            return true;
        }
    }
    // 2. $GNGGA / $GPGGA (Bản tin chuẩn mặc định — giới hạn 12 sats theo chuẩn NMEA)
    else if (strstr(fields[0], "GGA") != nullptr) {
        if (fCount >= 8) {
            int ggaSats = atoi(fields[7]);
            if (ggaSats >= 0 && (ggaSats != 12 || _numSV <= 12)) {
                _numSV = (uint8_t)ggaSats;
            }

            int fixQual = atoi(fields[6]);
            if (fixQual > 0 && fCount >= 10) {
                _gpsFix      = (fixQual == 1 || fixQual == 2) ? 3 : fixQual;
                _latitude    = convertNmeaCoord(fields[2], fields[3]);
                _longitude   = convertNmeaCoord(fields[4], fields[5]);
                _hdop        = atof(fields[8]);
                _altitudeMSL = atof(fields[9]);
            } else {
                _gpsFix = 0;
                if (fCount >= 9) _hdop = atof(fields[8]);
            }
            _lastValidMs = millis();
            return true;
        }
    }
    // 3. $GNRMC / $GPRMC
    else if (strstr(fields[0], "RMC") != nullptr) {
        if (fCount >= 8 && fields[2][0] == 'A') {
            _latitude  = convertNmeaCoord(fields[3], fields[4]);
            _longitude = convertNmeaCoord(fields[5], fields[6]);
            _speed     = atof(fields[7]) * 0.514444f;
            if (_gpsFix == 0) _gpsFix = 3;
            _lastValidMs = millis();
            return true;
        }
    }
    // 4. $GNGLL / $GPGLL
    else if (strstr(fields[0], "GLL") != nullptr) {
        if (fCount >= 7 && fields[6][0] == 'A') {
            _latitude  = convertNmeaCoord(fields[1], fields[2]);
            _longitude = convertNmeaCoord(fields[3], fields[4]);
            if (_gpsFix == 0) _gpsFix = 3;
            _lastValidMs = millis();
            return true;
        }
    }
    return false;
}

// =============================================================================
// ĐỌC & GIẢI MÃ LIÊN TỤC (ƯU TIÊN TUYỆT ĐỐI NHỊ PHÂN UBX-NAV-PVT)
// =============================================================================
bool GPS_UBLOX::read() {
    if (!_serial) return false;

    bool newPacketParsed = false;

    // Nếu quá 2 giây không nhận được gói UBX -> mở khóa dự phòng & xóa vận tốc Doppler cũ
    if (_ubxLocked && (millis() - _lastValidMs > 2000)) {
        _ubxLocked = false;
        _velN = 0.0f;
        _velE = 0.0f;
        _velD = 0.0f;
    }

    while (_serial->available() > 0) {
        uint8_t b = (uint8_t)_serial->read();

        // NHÁNH 1: NMEA dự phòng (chỉ chạy khi chưa khóa được UBX-NAV-PVT)
        if (!_ubxLocked && (b == '$' || _nmeaIdx > 0)) {
            if (b == '$') _nmeaIdx = 0;

            if (_nmeaIdx < sizeof(_nmeaBuf) - 1) {
                _nmeaBuf[_nmeaIdx++] = (char)b;
                if (b == '\n' || b == '\r') {
                    _nmeaBuf[_nmeaIdx] = '\0';
                    if (parseNmeaLine(_nmeaBuf)) {
                        newPacketParsed = true;
                    }
                    _nmeaIdx = 0;
                }
            } else {
                _nmeaIdx = 0;
            }
        }

        // NHÁNH 2: Giải mã gói nhị phân UBX (Sync 0xB5 0x62)
        switch (_state) {
        case WAIT_SYNC1:
            if (b == 0xB5) _state = WAIT_SYNC2;
            break;

        case WAIT_SYNC2:
            _state = (b == 0x62) ? WAIT_CLASS : WAIT_SYNC1;
            break;

        case WAIT_CLASS:
            _msgClass = b;
            _ckA = b; _ckB = b;
            _state = WAIT_ID;
            break;

        case WAIT_ID:
            _msgId = b;
            _ckA += b; _ckB += _ckA;
            _state = WAIT_LEN1;
            break;

        case WAIT_LEN1:
            _payloadLen = b;
            _ckA += b; _ckB += _ckA;
            _state = WAIT_LEN2;
            break;

        case WAIT_LEN2:
            _payloadLen |= ((uint16_t)b << 8);
            _ckA += b; _ckB += _ckA;
            _payloadIdx = 0;

            if (_payloadLen == 0) {
                _state = WAIT_CKA;
            } else if (_payloadLen > sizeof(_payload)) {
                resetParser();
            } else {
                _state = READ_PAYLOAD;
            }
            break;

        case READ_PAYLOAD:
            _payload[_payloadIdx++] = b;
            _ckA += b; _ckB += _ckA;
            if (_payloadIdx >= _payloadLen) {
                _state = WAIT_CKA;
            }
            break;

        case WAIT_CKA:
            _rcvCkA = b;
            _state = WAIT_CKB;
            break;

        case WAIT_CKB:
            _rcvCkB = b;
            if (_rcvCkA == _ckA && _rcvCkB == _ckB) {
                // Giải mã bản tin UBX-NAV-PVT (Class 0x01, ID 0x07, payload chuẩn 92 bytes)
                if (_msgClass == 0x01 && _msgId == 0x07 && _payloadLen >= 84) {
                    uint8_t  fixType = readU1(_payload + 20);
                    uint8_t  numSV   = readU1(_payload + 23); // Tổng vệ tinh thật (không bị trần 12!)
                    int32_t  lonRaw  = readI4(_payload + 24);
                    int32_t  latRaw  = readI4(_payload + 28);
                    int32_t  hMSLmm  = readI4(_payload + 36);
                    uint32_t hAccMm  = readU4(_payload + 40);
                    int32_t  velNmm  = readI4(_payload + 48); // Vận tốc Doppler Bắc (mm/s)
                    int32_t  velEmm  = readI4(_payload + 52); // Vận tốc Doppler Đông (mm/s)
                    int32_t  velDmm  = readI4(_payload + 56);
                    int32_t  gSpeed  = readI4(_payload + 60);

                    _latitude    = latRaw * 1e-7;
                    _longitude   = lonRaw * 1e-7;
                    _altitudeMSL = hMSLmm / 1000.0f;
                    _speed       = gSpeed / 1000.0f;
                    _velN        = velNmm / 1000.0f;
                    _velE        = velEmm / 1000.0f;
                    _velD        = velDmm / 1000.0f;
                    _hAcc        = hAccMm / 1000.0f;
                    _hdop        = readU2(_payload + 76) / 100.0f;
                    _numSV       = numSV;
                    _gpsFix      = fixType;

                    _ubxLocked      = true;
                    _nmeaIdx        = 0;
                    newPacketParsed = true;
                    _lastValidMs    = millis();
                }
            }
            resetParser();
            break;
        }
    }

    return newPacketParsed;
}
