#include "EspNowManager.h"
#include <esp_wifi.h>

EspNowManager espNetwork;
EspNowManager* EspNowManager::_instance = nullptr;
volatile bool _isSystemLinked = false;
static volatile uint32_t _lastLinkRxMs = 0; 

EspNowManager::EspNowManager() : _hasPeer(false) {
    _instance = this;
    memset(_peerMac, 0, 6);
}

bool EspNowManager::begin(DeviceRole role, const uint8_t* peerMac) {
    _myRole = role;
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    // Ep cung WiFi ve Kenh 1 de dong bo voi Drone
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    // In kenh WiFi thuc te de kiem tra
    uint8_t primaryChan;
    wifi_second_chan_t secondChan;
    esp_wifi_get_channel(&primaryChan, &secondChan);
    Serial.printf("[GCS WIFI] Kenh hoat dong: %d\n", primaryChan);

    if (esp_now_init() != ESP_OK) return false;

    esp_now_register_send_cb(onDataSent);
    esp_now_register_recv_cb(onDataRecv);

    if (peerMac != nullptr) {
        memcpy(_peerMac, peerMac, 6);
        if (addPeer(_peerMac)) _hasPeer = true;
    }
    return true;
}

bool EspNowManager::isLinked() {
    if (_isSystemLinked && (millis() - _lastLinkRxMs) > 3000) {
        _isSystemLinked = false;
    }
    return _isSystemLinked;
}

bool EspNowManager::addPeer(const uint8_t* mac) {
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, mac, 6);
    peerInfo.channel = 1;
    peerInfo.encrypt = false;
    return (esp_now_add_peer(&peerInfo) == ESP_OK);
}

bool EspNowManager::sendTelemetry(TelemetryPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(TelemetryPacket)) == ESP_OK);
}

bool EspNowManager::sendPidPacket(PidPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(PidPacket)) == ESP_OK);
}

bool EspNowManager::sendCommandPacket(CommandPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(CommandPacket)) == ESP_OK);
}

bool EspNowManager::sendGpsPacket(GpsPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(GpsPacket)) == ESP_OK);
}

// =========================================================================
// HÀM NGẮT NHẬN DỮ LIỆU TỪ DRONE (ON DATA RECEIVE)
// =========================================================================
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void EspNowManager::onDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len)
#else
void EspNowManager::onDataRecv(const uint8_t *mac_addr, const uint8_t *data, int int_len)
#endif
{
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    const uint8_t *sender_mac = info->src_addr;
#else
    const uint8_t *sender_mac = mac_addr;
    int len = int_len; // Gán lại để dùng biến len chung cho code bên dưới
#endif

    if (len >= 1 && _instance != nullptr && sender_mac != nullptr) {
        uint8_t msgType = data[0];
        _isSystemLinked = true;
        _lastLinkRxMs   = millis();

        // TRƯỜNG HỢP 1: Gói tin GPS truyền từ Drone (msgType = GPS_DATA = 6, kiểm tra chặt kích thước tránh đọc tràn bộ nhớ)
        if (msgType == GPS_DATA && len == sizeof(GpsPacket)) {
            GpsPacket pkg = {};
            memcpy(&pkg, data, sizeof(GpsPacket));
            if (_instance->_myRole == ROLE_GCS) {
                if (!_instance->_hasPeer) {
                    _instance->addPeer(sender_mac);
                    memcpy(_instance->_peerMac, sender_mac, 6);
                    _instance->_hasPeer = true;
                    Serial.println("[GCS] Tu dong tai thiet lap lien ket voi Drone qua GPS!");
                }
                // Định dạng: GPS,lat,lon,sats,hdop,speed,velN,velE,alt,fix,hAcc,posError2D,kalmanLat,kalmanLon
                Serial.printf("GPS,%.7f,%.7f,%u,%.2f,%.2f,%.3f,%.3f,%.2f,%u,%.2f,%.2f,%.7f,%.7f\n", 
                              pkg.lat, pkg.lon, pkg.numSV, pkg.hdop, pkg.speed,
                              pkg.velN, pkg.velE,
                              pkg.alt, pkg.gpsFix, pkg.hAcc, pkg.posError2D,
                              pkg.kalmanLat, pkg.kalmanLon);
            }
        }
        // TRƯỜNG HỢP 2: Gói tin Telemetry hoặc PING
        else if ((msgType == TELEMETRY || msgType == PING || msgType == CONNECT_ACK) && len == sizeof(TelemetryPacket)) {
            TelemetryPacket pkg = {};
            memcpy(&pkg, data, sizeof(TelemetryPacket));

            if (_instance->_myRole == ROLE_GCS) {
                if (!_instance->_hasPeer) {
                    _instance->addPeer(sender_mac);
                    memcpy(_instance->_peerMac, sender_mac, 6);
                    _instance->_hasPeer = true;
                    Serial.println("[GCS] Tu dong tai thiet lap lien ket voi Drone!");
                }

                if (pkg.msgType == PING) {
                    TelemetryPacket ackPkg = {};
                    ackPkg.msgType   = CONNECT_ACK;
                    ackPkg.timestamp = millis();
                    _instance->sendTelemetry(ackPkg);
                } 
                else if (pkg.msgType == TELEMETRY) {
                    pkg.msgText[sizeof(pkg.msgText) - 1] = '\0';
                    Serial.printf("TELE,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u,%u,%u,%d,%d,%u,%u,%u,%u,%u,%u,%u,%s\n", 
                                  pkg.roll, pkg.pitch, pkg.yaw, pkg.alt, pkg.rawAlt, pkg.targetAlt, pkg.timestamp, pkg.armed, pkg.flightMode,
                                  pkg.msgId, pkg.msgSeverity, 
                                  pkg.rcRoll, pkg.rcPitch, pkg.rcThrottle, pkg.rcYaw, pkg.rcArm, pkg.rcCh6, pkg.rcMode,
                                  pkg.msgText);
                }
            }     
        }
        // TRƯỜNG HỢP 3: Gói tin xác nhận cấu hình PID
        else if (msgType == PID_TUNING && len == sizeof(PidPacket)) {
            if (_instance->_myRole == ROLE_GCS) {
                Serial.println("[GCS] Drone phan hoi: Da cap nhat thong so PID an toan!");
            }
        }
        // TRƯỜNG HỢP 4: Drone gửi dữ liệu tham số về GCS (Full Parameter List)
        else if (msgType == PARAM_DATA && len == sizeof(ParamDataPacket)) {
            ParamDataPacket pkt = {};
            memcpy(&pkt, data, sizeof(ParamDataPacket));
            if (_instance->_myRole == ROLE_GCS) {
                pkt.name[sizeof(pkt.name) - 1] = '\0';
                Serial.printf("PARAM,%s,%.7g\n", pkt.name, pkt.value);
                if (pkt.is_last) {
                    Serial.println("PARAM_END");
                }
            }
        }
        // TRƯỜNG HỢP 5: Gói tin dữ liệu thô cảm biến IMU (ax, ay, az, gx, gy, gz)
        // Format: "IMU,ax,ay,az,gx,gy,gz,timestamp\n"
        else if (msgType == IMU_RAW_DATA && len == sizeof(ImuRawPacket)) {
            ImuRawPacket* pkt = (ImuRawPacket*)data;
            if (_instance->_myRole == ROLE_GCS) {
                Serial.printf("IMU,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%u\n",
                              pkt->ax, pkt->ay, pkt->az,
                              pkt->gx, pkt->gy, pkt->gz,
                              pkt->timestamp);
            }
        }
        // TRƯỜNG HỢP 6: Phản hồi xác nhận nạp Waypoint (MISSION_ACK)
        else if (msgType == MISSION_ACK && len == sizeof(MissionAckPacket)) {
            MissionAckPacket* pkt = (MissionAckPacket*)data;
            if (_instance->_myRole == ROLE_GCS) {
                Serial.printf("MISSION_ACK,%u,%u,%u\n", pkt->receivedIndex, pkt->totalStored, pkt->status);
            }
        }
        // TRƯỜNG HỢP 7: Dữ liệu 1 điểm Waypoint truyền ngược từ Drone (MISSION_WP_DATA)
        else if (msgType == MISSION_WP_DATA && len == sizeof(MissionWpDataPacket)) {
            MissionWpDataPacket* pkt = (MissionWpDataPacket*)data;
            if (_instance->_myRole == ROLE_GCS) {
                Serial.printf("MISSION_WP,%u,%u,%u,%d,%d,%.2f,%.1f,%.1f,%u\n",
                              pkt->wpIndex, pkt->totalWps, pkt->action,
                              pkt->lat_e7, pkt->lon_e7, pkt->alt_m,
                              pkt->stayTime_s, pkt->acceptanceRadius_m,
                              pkt->isLast);
            }
        }
    }
}

// =========================================================================
// HÀM NGẮT BÁO CÁO TRẠNG THÁI GỬI (ON DATA SENT)
// =========================================================================
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void EspNowManager::onDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status)
#else
void EspNowManager::onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
#endif
{
    // Có thể bỏ trống, hoặc thêm logic in ra Serial nếu muốn debug đường truyền vật lý
}

// Gửi gói PARAM_SET (ghi một tham số xuống Drone)
bool EspNowManager::sendParamSetPacket(ParamSetPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(ParamSetPacket)) == ESP_OK);
}

// Gửi gói PARAM_REQUEST (yêu cầu Drone gửi toàn bộ tham số về)
bool EspNowManager::sendParamRequestPacket(ParamRequestPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(ParamRequestPacket)) == ESP_OK);
}

// Gửi gói IMU_RAW_DATA (dự phòng — thường Drone gửi chủ động, GCS Bridge chỉ nhận)
bool EspNowManager::sendImuRawPacket(ImuRawPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(ImuRawPacket)) == ESP_OK);
}

// Gửi gói cấu hình CH6 Tuning xuống Drone
bool EspNowManager::sendCh6TunePacket(Ch6TunePacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(Ch6TunePacket)) == ESP_OK);
}

// Gửi gói MISSION_CLEAR_CMD (xóa toàn bộ Waypoints trên Drone)
bool EspNowManager::sendMissionClear(MissionClearPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionClearPacket)) == ESP_OK);
}

// Gửi gói MISSION_WP_SET (nạp 1 Waypoint xuống Drone)
bool EspNowManager::sendMissionWpPacket(MissionWpPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionWpPacket)) == ESP_OK);
}

// Gửi gói MISSION_REQUEST (yêu cầu Drone đọc lộ trình về GCS)
bool EspNowManager::sendMissionRequest(MissionRequestPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionRequestPacket)) == ESP_OK);
}