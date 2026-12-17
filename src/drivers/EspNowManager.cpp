#include "EspNowManager.h"
#include "../config/Config.h" // Nhập Config.h để truy xuất các biến PID toàn cục
#include "../control/Controller.h"
#include "../control/Ch6Tuner.h"
#include "RC_Receiver.h"
#include "../system/ParamManager.h" // Quản lý toàn bộ tham số hệ thống runtime
#include "../mission/MissionManager.h" // Module lưu trữ Mission độc lập (Ping-Pong + Flash NVS)
#include <esp_wifi.h>

// --- Khai báo cờ NVS & Điều khiển được định nghĩa ở FlightTasks.cpp / ParamManager.cpp ---
extern volatile bool isSystemArmed;
extern volatile bool pendingPidSave;
extern volatile bool pendingCh6SaveOnDisarm;
extern volatile bool pendingGcsCalibAccel;
extern volatile bool pendingGcsCalibRc;
extern volatile bool pendingGcsCalibCompass;
extern volatile bool pendingParamRequest;
extern volatile bool isImuStreaming;

static portMUX_TYPE _pidMux = portMUX_INITIALIZER_UNLOCKED;

EspNowManager espNetwork;
EspNowManager* EspNowManager::_instance = nullptr;
volatile bool _isSystemLinked = false;
static volatile uint32_t _lastLinkTxOkMs = 0; 

EspNowManager::EspNowManager() : _isBootMode(true), _hasPeer(false), _msgQueue(nullptr) {
    _instance = this;
    memset(_peerMac, 0, 6);
    _currentMsgId = 0;
    _currentMsgSendCount = 0;
    _lastSentMsg.severity = 0;
    memset(_lastSentMsg.text, 0, sizeof(_lastSentMsg.text));
}

bool EspNowManager::begin(DeviceRole role, const uint8_t* peerMac) {
    _myRole = role;
    if (_msgQueue == nullptr) {
        _msgQueue = xQueueCreate(MSG_QUEUE_MAX, sizeof(QueuedMessage));
    }
    WiFi.mode(WIFI_STA);

    // Ep cung WiFi ve Kenh 1 de dong bo voi GCS
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    // In kenh WiFi de chan doan
    uint8_t primaryChan;
    wifi_second_chan_t secondChan;
    esp_wifi_get_channel(&primaryChan, &secondChan);
    Serial.printf("[DRONE WIFI] Kenh hoat dong: %d\n", primaryChan);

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
    if (_isSystemLinked && _lastLinkTxOkMs != 0 && (millis() - _lastLinkTxOkMs) > 5000) {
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
    
    // Gửi lặp 5 lần mỗi tin nhắn mới từ FreeRTOS Queue để chống mất gói
    if (_currentMsgSendCount > 0) {
        data.msgId = _currentMsgId;
        data.msgSeverity = _lastSentMsg.severity;
        strncpy(data.msgText, _lastSentMsg.text, sizeof(data.msgText) - 1);
        data.msgText[sizeof(data.msgText) - 1] = '\0';

        _currentMsgSendCount++;
        if (_currentMsgSendCount >= 5) {
            _currentMsgSendCount = 0;
        }
    } else if (_msgQueue != nullptr && xQueueReceive(_msgQueue, &_lastSentMsg, 0) == pdTRUE) {
        _currentMsgId++;
        if (_currentMsgId == 0) _currentMsgId = 1; // Tránh ID = 0 (No Message)

        data.msgId = _currentMsgId;
        data.msgSeverity = _lastSentMsg.severity;
        strncpy(data.msgText, _lastSentMsg.text, sizeof(data.msgText) - 1);
        data.msgText[sizeof(data.msgText) - 1] = '\0';

        _currentMsgSendCount = 1;
    } else {
        // Hàng đợi trống, tiếp tục gửi tin nhắn cuối cùng nhưng không đổi ID
        data.msgId = _currentMsgId;
        data.msgSeverity = _lastSentMsg.severity;
        strncpy(data.msgText, _lastSentMsg.text, sizeof(data.msgText) - 1);
        data.msgText[sizeof(data.msgText) - 1] = '\0';
    }
    
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(TelemetryPacket)) == ESP_OK);
}

// Gửi gói PING / CONNECT_ACK trực tiếp (không chạm vào _msgQueue để không làm rơi tin nhắn GCS)
bool EspNowManager::sendPingPacket(TelemetryPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(TelemetryPacket)) == ESP_OK);
}

// Hàm gửi gói cấu hình PID từ GCS sang Drone
bool EspNowManager::sendPidPacket(PidPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(PidPacket)) == ESP_OK);
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void EspNowManager::onDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
    const uint8_t *sender_mac = info->src_addr;
#else
void EspNowManager::onDataRecv(const uint8_t *mac_addr, const uint8_t *data, int int_len) {
    const uint8_t *sender_mac = mac_addr;
    int len = int_len;
#endif

    if (_instance == nullptr || sender_mac == nullptr) return;

    // Chống cướp địa chỉ MAC (MAC Hijacking):
    // Nếu là DRONE và đã đăng ký địa chỉ MAC cố định của trạm GCS -> Từ chối mọi gói tin từ ESP32 lạ trên Kênh 1!
    if (_instance->_myRole == ROLE_DRONE && _instance->_hasPeer) {
        if (memcmp(_instance->_peerMac, sender_mac, 6) != 0) {
            return;
        }
    } else if (!_instance->_hasPeer || memcmp(_instance->_peerMac, sender_mac, 6) != 0) {
        _instance->addPeer(sender_mac);
        memcpy(_instance->_peerMac, sender_mac, 6);
        _instance->_hasPeer = true;
    }

    if (len == sizeof(TelemetryPacket)) {
        TelemetryPacket pkg = {};
        memcpy(&pkg, data, sizeof(TelemetryPacket));

        if (_instance->_myRole == ROLE_DRONE && pkg.msgType == CONNECT_ACK) {
            _lastLinkTxOkMs = millis();
            if (!_isSystemLinked) {
                _isSystemLinked = true;
                _instance->sendGCSMessage(0, "KET NOI OK! He thong da san sang.");
            }
        }
        else if (_instance->_myRole == ROLE_GCS) {
            if (pkg.msgType == PING) {
                if (!_instance->_hasPeer) {
                    _instance->addPeer(sender_mac);
                    memcpy(_instance->_peerMac, sender_mac, 6);
                    _instance->_hasPeer = true;
                    Serial.println("\n======================================");
                    Serial.println("  [OK] DA KET NOI THANH CONG VOI DRONE! ");
                    Serial.println("======================================");
                }
                TelemetryPacket ackPkg = {};
                ackPkg.msgType   = CONNECT_ACK;
                ackPkg.timestamp = millis();
                _instance->sendPingPacket(ackPkg);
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
    else if (len == sizeof(PidPacket)) {
        PidPacket pkg = {};
        memcpy(&pkg, data, sizeof(PidPacket));
        if (_instance->_myRole == ROLE_DRONE && pkg.msgType == PID_TUNING) {
            // Đồng bộ nguyên tử (Atomic Spinlock) 27 biến PID để Core 1 không đọc lệch pha
            taskENTER_CRITICAL(&_pidMux);
            KP_ANGLE_ROLL   = pkg.kp_angle_roll;
            KP_ANGLE_PITCH  = pkg.kp_angle_pitch;
            KP_ANGLE_YAW    = pkg.kp_angle_yaw;

            KP_RATE_ROLL    = pkg.kp_rate_roll;
            KI_RATE_ROLL    = pkg.ki_rate_roll;
            KD_RATE_ROLL    = pkg.kd_rate_roll;
            
            KP_RATE_PITCH   = pkg.kp_rate_pitch;
            KI_RATE_PITCH   = pkg.ki_rate_pitch;
            KD_RATE_PITCH   = pkg.kd_rate_pitch;
            
            KP_RATE_YAW     = pkg.kp_rate_yaw;
            KI_RATE_YAW     = pkg.ki_rate_yaw;
            KD_RATE_YAW     = pkg.kd_rate_yaw;

            PID_ALT_P       = pkg.kp_alt;
            PID_ALT_I       = pkg.ki_alt;
            PID_ALT_D       = pkg.kd_alt;
            PID_ALT_POS_P   = pkg.kp_alt_pos;

            PID_POS_P               = pkg.kp_pos_pos;
            PID_VEL_XY_P            = pkg.kp_pos_vel;
            PID_VEL_XY_I            = pkg.ki_pos_vel;
            PID_VEL_XY_D            = pkg.kd_pos_vel;

            MAX_ACCEL_XY            = pkg.max_accel_xy;
            MAX_VEL_XY              = pkg.max_vel_xy;
            MAX_VEL_XY_STICK        = pkg.max_vel_xy_stick;
            MAX_LEAN_ANGLE_POSHOLD  = pkg.max_lean_angle_poshold;

            // Cập nhật tần số cắt bộ lọc từ gói tin GCS
            GYRO_CUTOFF_FREQ  = pkg.gyro_lpf;
            ACCEL_CUTOFF_FREQ = pkg.accel_lpf;
            DTERM_CUTOFF_FREQ = pkg.dterm_lpf;
            taskEXIT_CRITICAL(&_pidMux);

            // Dựng cờ lưu NVS: Task_Telemetry sẽ chỉ ghi Flash khi !isSystemArmed (an toàn tuyệt đối trên không)
            pendingPidSave = true;

            // Gửi phản hồi ACK về Dongle + thông báo lên GCS UI
            _instance->sendPidPacket(pkg);
            _instance->sendGCSMessage(0, "PID: Da cap nhat RAM (luu Flash khi Disarm)");
            Serial.println("[DRONE] Da cap nhat PID trong RAM. Se ghi Flash an toan khi DISARM.");
        }
    }
    else if (len == sizeof(CommandPacket) && data[0] == GCS_CMD) {
        CommandPacket* pkg = (CommandPacket*)data;
        if (_instance->_myRole == ROLE_DRONE) {
            if (pkg->cmdChar == 'c' || pkg->cmdChar == 'C') {
                pendingGcsCalibAccel = true;
            }
            else if (pkg->cmdChar == 'm' || pkg->cmdChar == 'M') {
                pendingGcsCalibCompass = true;
            }
            else if (pkg->cmdChar == 'r' || pkg->cmdChar == 'R') {
                pendingGcsCalibRc = true;
            }
            else if (pkg->cmdChar == 'S') {
                isImuStreaming = true;
            }
            else if (pkg->cmdChar == 's') {
                isImuStreaming = false;
            }
            // Ràng buộc 4: Lưu tham số vừa tune qua ESP-NOW
            else if (pkg->cmdChar == 'W' || pkg->cmdChar == 'w') {
                if (!isSystemArmed) {
                    ch6Tuner.disable();
                    pendingPidSave = true;
                    _instance->sendGCSMessage(0, "TUNE: Da luu vao Flash NVS thanh cong!");
                } else {
                    ch6Tuner.disable();
                    pendingCh6SaveOnDisarm = true;
                    _instance->sendGCSMessage(0, "TUNE: Da chot RAM, se tu dong ghi Flash khi Disarm!");
                }
            }
            else if (pkg->cmdChar == 'x') {
                ch6Tuner.disable();
                _instance->sendGCSMessage(0, "TUNE: Da tat tuning CH6");
            }
        }
    }
    // ── AUTO MISSION: KÉO TỪNG ĐIỂM PHI TRẠNG THÁI (CHUẨN MAVLINK / INAV MSP_WP) ──
    else if ((len == sizeof(MissionRequestPacket) || len == 1) && data[0] == MISSION_REQUEST) {
        if (_instance->_myRole == ROLE_DRONE) {
            uint8_t reqIdx = (len == sizeof(MissionRequestPacket))
                                 ? ((const MissionRequestPacket*)data)->wpIndex
                                 : 0;
            MissionWaypoint wp = {};
            uint8_t total = 0;
            MissionWpDataPacket reply = {};
            reply.msgType = MISSION_WP_DATA;

            if (missionManager.getActiveItem(reqIdx, wp, total) && total > 0) {
                reply.wpIndex            = reqIdx;
                reply.totalWps           = total;
                reply.action             = wp.action;
                reply.lat_e7             = wp.lat_e7;
                reply.lon_e7             = wp.lon_e7;
                reply.alt_m              = wp.alt_m;
                reply.stayTime_s         = wp.stayTime_s;
                reply.acceptanceRadius_m = wp.acceptanceRadius_m;
                reply.isLast             = (reqIdx + 1 >= total) ? 1 : 0;
            } else {
                reply.wpIndex  = reqIdx;
                reply.totalWps = total; // 0 nếu trống
                reply.isLast   = 1;
            }
            _instance->sendMissionWpData(reply);
        }
    }
    // Gói tin CH6_TUNE_SET: GCS gửi cấu hình Tuning núm xoay CH6
    else if (len == sizeof(Ch6TunePacket) && data[0] == CH6_TUNE_SET) {
        Ch6TunePacket* pkg = (Ch6TunePacket*)data;
        if (_instance->_myRole == ROLE_DRONE) {
            RCData rcd;
            rc.readRCData(rcd);
            ch6Tuner.setTuneConfig(pkg->tuneType, pkg->minVal, pkg->maxVal, rcd.ch6PWM);
            _instance->sendGCSMessage(0, "TUNE: Chon %s, xoay num >15us de bat dau", Ch6Tuner::getParamNameById(pkg->tuneType));
        }
    }
    // ── FULL PARAMETER LIST ────────────────────────────────────────────────────
    // Gói PARAM_SET (25 bytes): GCS ghi một tham số vào Drone
    else if (len == sizeof(ParamSetPacket) && data[0] == PARAM_SET) {
        ParamSetPacket* pkg = (ParamSetPacket*)data;
        if (_instance->_myRole == ROLE_DRONE) {
            char safeName[20];
            strncpy(safeName, pkg->name, 19);
            safeName[19] = '\0';
            if (setParamByName(safeName, pkg->value)) {
                // Dựng cờ để Core 1 tự gọi applyParams(), và Task_Telemetry ghi Flash khi DISARM
                pendingParamApply = true;
                pendingParamSave  = true;
            }
        }
    }
    // ── GÓI TIN ĐỘ DÀI 1 BYTE (msgType only) ───────────────────────────────────
    else if (len == 1) {
        uint8_t msgType = data[0];
        if (_instance->_myRole == ROLE_DRONE) {
            // 1. Gói PARAM_REQUEST (1 byte): GCS yêu cầu đọc toàn bộ tham số
            if (msgType == PARAM_REQUEST) {
                pendingParamRequest = true;
            }
            // 2. Gói MISSION_CLEAR_CMD (1 byte): GCS yêu cầu xóa sạch Waypoints trên RAM & Flash NVS
            else if (msgType == MISSION_CLEAR_CMD) {
                if (!missionManager.handleClear(isSystemArmed)) {
                    MissionAckPacket ack;
                    ack.msgType       = MISSION_ACK;
                    ack.receivedIndex = 0;
                    ack.totalStored   = missionManager.getActiveCount();
                    ack.status        = 1; // 1 = REJECTED_ARMED / BUSY
                    _instance->sendMissionAck(ack);
                    _instance->sendGCSMessage(2, "[WARNING] Tu choi xoa WP: Drone dang bay/ban NVS!");
                }
                // Nếu handleClear() thành công -> Task_Telemetry ghi xong NVS sẽ tự phát MISSION_ACK!
            }
        }
    }
    // ── AUTO MISSION PACKETS (100% WIRELESS ESP-NOW) ───────────────────────────
    // Gói MISSION_WP_SET (24 bytes): GCS nạp 1 điểm Waypoint tuần tự vào MissionManager Ping-Pong
    else if (len == sizeof(MissionWpPacket) && data[0] == MISSION_WP_SET) {
        MissionWpPacket* pkg = (MissionWpPacket*)data;
        if (_instance->_myRole == ROLE_DRONE) {
            bool sendAckNow = true;
            uint8_t st = missionManager.handleWriteItem(
                pkg->wpIndex, pkg->totalWps, pkg->action,
                pkg->lat_e7, pkg->lon_e7, pkg->alt_m,
                pkg->stayTime_s, pkg->acceptanceRadius_m,
                isSystemArmed, sendAckNow
            );

            if (sendAckNow) {
                MissionAckPacket ack;
                ack.msgType       = MISSION_ACK;
                ack.receivedIndex = pkg->wpIndex;
                ack.totalStored   = (st == 0) ? (pkg->wpIndex + 1) : missionManager.getActiveCount();
                ack.status        = st;
                _instance->sendMissionAck(ack);
            }

            if (st == 1) {
                _instance->sendGCSMessage(2, "[WARNING] Tu choi nap WP: Drone dang bay/ban NVS!");
            } else if (st == 3) {
                _instance->sendGCSMessage(2, "[WARNING] WP #%u sai thu tu hoac du lieu khong hop le!", pkg->wpIndex);
            }
        }
    }
}

bool EspNowManager::sendMissionClear(MissionClearPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionClearPacket)) == ESP_OK);
}

bool EspNowManager::sendMissionWpPacket(MissionWpPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionWpPacket)) == ESP_OK);
}

bool EspNowManager::sendMissionAck(MissionAckPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionAckPacket)) == ESP_OK);
}

bool EspNowManager::sendMissionRequest(MissionRequestPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionRequestPacket)) == ESP_OK);
}

bool EspNowManager::sendMissionWpData(MissionWpDataPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(MissionWpDataPacket)) == ESP_OK);
}

bool EspNowManager::sendCh6TunePacket(Ch6TunePacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(Ch6TunePacket)) == ESP_OK);
}

bool EspNowManager::sendCommandPacket(CommandPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(CommandPacket)) == ESP_OK);
}

bool EspNowManager::sendGpsPacket(GpsPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(GpsPacket)) == ESP_OK);
}

// Gửi một gói PARAM_DATA về GCS (gọi lặp từ Task_Telemetry khi pendingParamRequest=true)
bool EspNowManager::sendParamData(ParamDataPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(ParamDataPacket)) == ESP_OK);
}

// Gửi một gói IMU_RAW_DATA (ax, ay, az, gx, gy, gz) về GCS
bool EspNowManager::sendImuRawPacket(ImuRawPacket &data) {
    if (!_hasPeer) return false;
    return (esp_now_send(_peerMac, (uint8_t *)&data, sizeof(ImuRawPacket)) == ESP_OK);
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void EspNowManager::onDataSent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
    (void)info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        _lastLinkTxOkMs = millis();
    }
}
#else
void EspNowManager::onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void)mac_addr;
    if (status == ESP_NOW_SEND_SUCCESS) {
        _lastLinkTxOkMs = millis();
    }
}
#endif

void EspNowManager::sendGCSMessage(uint8_t severity, const char* format, ...) {
    char tempBuf[48];
    va_list args;
    va_start(args, format);
    vsnprintf(tempBuf, sizeof(tempBuf), format, args);
    va_end(args);

    // 1. Luôn in ra Serial USB của Drone nếu đang cắm cáp
    Serial.printf("[LOG] Sev:%d | %s\n", severity, tempBuf);

    // 2. NẾU ĐANG TRONG GIAI ĐOẠN BOOT: Chỉ phát trực tiếp ra sóng nếu đã bắt tay thành công với GCS
    if (_isBootMode && _hasPeer && _isSystemLinked) {
        TelemetryPacket bootPkt;
        memset(&bootPkt, 0, sizeof(bootPkt));
        bootPkt.msgType = TELEMETRY;
        bootPkt.timestamp = millis();

        _currentMsgId++;
        if (_currentMsgId == 0) _currentMsgId = 1;

        bootPkt.msgId = _currentMsgId;
        bootPkt.msgSeverity = severity;
        strncpy(bootPkt.msgText, tempBuf, sizeof(bootPkt.msgText) - 1);
        bootPkt.msgText[sizeof(bootPkt.msgText) - 1] = '\0';

        // Phát 3 lần liên tiếp (cách nhau 5ms để tầng MAC 802.11 xử lý ACK, chống tràn TX)
        for (int i = 0; i < 3; i++) {
            esp_now_send(_peerMac, (uint8_t *)&bootPkt, sizeof(TelemetryPacket));
            delay(5);
        }
        return; // Đã gửi thẳng và GCS đã nhận, thoát luôn không cần lưu Queue
    }

    // 3. LƯU VÀO HÀNG ĐỢI FREERTOS MPSC (An toàn đa luồng cho cả Core 0 và Core 1)
    if (_msgQueue == nullptr) {
        _msgQueue = xQueueCreate(MSG_QUEUE_MAX, sizeof(QueuedMessage));
    }
    if (_msgQueue != nullptr) {
        QueuedMessage qMsg;
        qMsg.severity = severity;
        memset(qMsg.text, 0, sizeof(qMsg.text));
        strncpy(qMsg.text, tempBuf, sizeof(qMsg.text) - 1);
        if (xQueueSend(_msgQueue, &qMsg, 0) != pdTRUE) {
            Serial.println("[WARN] GCS Message Queue FULL!");
        }
    }
}