#include <Arduino.h>
#include "EspNowManager.h"

void setup() {
    Serial.begin(115200);
    delay(2000); 
    
    Serial.println("\n[GCS] Dang khoi dong Tram Mat Dat...");
    
    if (espNetwork.begin(ROLE_GCS)) {
        Serial.println("[GCS] Khoi tao ESP-NOW THANH CONG!");
 
        // In thong tin MAC chinh thuc sau khi chip WiFi da khoi dong xong
        Serial.print("[GCS] STA MAC ADDRESS (Chinh thuc): ");
        Serial.println(WiFi.macAddress());
 
        Serial.println("[GCS] Dang cho Drone ket noi va gui du lieu...\n");
    } else {
        Serial.println("[GCS] LOI CRITICAL: Khong the khoi tao ESP-NOW.");
        while(1); 
    }
}

void loop() {
    if (Serial.available() > 0) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();
        
        if (cmd.startsWith("SET_PID,")) {
            PidPacket pidPkg;
            pidPkg.msgType = PID_TUNING;
            
            // Tách đúng 27 tham số thực tế từ App gửi xuống (24 PID/Limits + 3 LPF)
            int parsed = sscanf(cmd.c_str(), "SET_PID,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", 
                                &pidPkg.kp_angle_roll, &pidPkg.kp_angle_pitch, &pidPkg.kp_angle_yaw,
                                &pidPkg.kp_rate_roll,  &pidPkg.ki_rate_roll,  &pidPkg.kd_rate_roll,
                                &pidPkg.kp_rate_pitch, &pidPkg.ki_rate_pitch, &pidPkg.kd_rate_pitch,
                                &pidPkg.kp_rate_yaw,   &pidPkg.ki_rate_yaw,   &pidPkg.kd_rate_yaw,
                                &pidPkg.kp_alt_pos,
                                &pidPkg.kp_alt,        &pidPkg.ki_alt,        &pidPkg.kd_alt,
                                &pidPkg.kp_pos_pos,
                                &pidPkg.kp_pos_vel,    &pidPkg.ki_pos_vel,    &pidPkg.kd_pos_vel,
                                &pidPkg.max_accel_xy,  &pidPkg.max_vel_xy,    &pidPkg.max_vel_xy_stick, &pidPkg.max_lean_angle_poshold,
                                &pidPkg.gyro_lpf,      &pidPkg.accel_lpf,     &pidPkg.dterm_lpf);
            
            if (parsed == 27) { 
                if (espNetwork.sendPidPacket(pidPkg)) {
                    Serial.println("[GCS] Da gui thong so PID va Position Limits moi den Drone!");
                } else {
                    Serial.println("[GCS] LOI: Gui that bai (Drone chua ket noi).");
                }
            } else {
                Serial.printf("[GCS] LOI: Cu phap lenh SET_PID bi sai (Parse duoc %d/27)!\n", parsed);
            }
        }
        else if (cmd == "c" || cmd == "C") {
            CommandPacket cmdPkg;
            cmdPkg.msgType = GCS_CMD;
            cmdPkg.cmdChar = 'c';
            if (espNetwork.sendCommandPacket(cmdPkg)) {
                Serial.println("[GCS] Da gui lenh Calib Accel den Drone!");
            } else {
                Serial.println("[GCS] LOI: Gui that bai (Drone chua ket noi).");
            }
        }
        else if (cmd == "m" || cmd == "M") {
            CommandPacket cmdPkg;
            cmdPkg.msgType = GCS_CMD;
            cmdPkg.cmdChar = 'm';
            if (espNetwork.sendCommandPacket(cmdPkg)) {
                Serial.println("[GCS] Da gui lenh Calib Compass den Drone!");
            } else {
                Serial.println("[GCS] LOI: Gui that bai (Drone chua ket noi).");
            }
        }
        else if (cmd == "r" || cmd == "R") {
            CommandPacket cmdPkg;
            cmdPkg.msgType = GCS_CMD;
            cmdPkg.cmdChar = 'r';
            if (espNetwork.sendCommandPacket(cmdPkg)) {
                Serial.println("[GCS] Da gui lenh Calib RC den Drone!");
            } else {
                Serial.println("[GCS] LOI: Gui that bai (Drone chua ket noi).");
            }
        }
        // ── FULL PARAMETER LIST ─────────────────────────────────────────────────
        // Lệnh đọc toàn bộ tham số từ Drone: "GET_PARAMS"
        else if (cmd == "GET_PARAMS") {
            ParamRequestPacket pkt;
            pkt.msgType = PARAM_REQUEST;
            if (espNetwork.sendParamRequestPacket(pkt)) {
                Serial.println("[GCS] Da gui yeu cau doc toan bo tham so den Drone...");
            } else {
                Serial.println("[GCS] LOI: Gui GET_PARAMS that bai (Drone chua ket noi).");
            }
        }
        // Lệnh ghi một tham số vào Drone: "SET_PARAM,TEN_THAM_SO,GIA_TRI"
        else if (cmd.startsWith("SET_PARAM,")) {
            ParamSetPacket pkt;
            pkt.msgType = PARAM_SET;
            char nameBuf[20] = "";
            float val = 0.0f;
            int parsed = sscanf(cmd.c_str(), "SET_PARAM,%19[^,],%f", nameBuf, &val);
            if (parsed == 2) {
                strncpy(pkt.name, nameBuf, 19);
                pkt.name[19] = '\0';
                pkt.value = val;
                if (espNetwork.sendParamSetPacket(pkt)) {
                    Serial.printf("[GCS] Da gui SET_PARAM %s = %.5g den Drone!\n", pkt.name, pkt.value);
                } else {
                    Serial.println("[GCS] LOI: Gui SET_PARAM that bai (Drone chua ket noi).");
                }
            } else {
                Serial.println("[GCS] LOI: Cu phap lenh SET_PARAM sai! Dung: SET_PARAM,TEN,GIA_TRI");
            }
        }
        // ── BẬT / TẮT STREAM DỮ LIỆU IMU THÔ (TAB 2 GCS) ────────────────────────
        else if (cmd == "STREAM_IMU_ON") {
            CommandPacket cmdPkg;
            cmdPkg.msgType = GCS_CMD;
            cmdPkg.cmdChar = 'S';
            espNetwork.sendCommandPacket(cmdPkg);
        }
        else if (cmd == "STREAM_IMU_OFF") {
            CommandPacket cmdPkg;
            cmdPkg.msgType = GCS_CMD;
            cmdPkg.cmdChar = 's';
            espNetwork.sendCommandPacket(cmdPkg);
        }
        // ── LỆNH TUNING NÚM XOAY CH6 (ARDUPILOT STYLE) ──────────────────────────
        else if (cmd.startsWith("SET_TUNE,")) {
            int paramId = 0;
            float minVal = 0.0f, maxVal = 0.0f;
            int parsed = sscanf(cmd.c_str(), "SET_TUNE,%d,%f,%f", &paramId, &minVal, &maxVal);
            if (parsed == 3) {
                Ch6TunePacket tunePkg;
                tunePkg.msgType = CH6_TUNE_SET;
                tunePkg.tuneType = (uint8_t)paramId;
                tunePkg.minVal = minVal;
                tunePkg.maxVal = maxVal;
                if (espNetwork.sendCh6TunePacket(tunePkg)) {
                    Serial.printf("[GCS] Da gui SET_TUNE Param=%d (%.4f - %.4f) den Drone!\n", paramId, minVal, maxVal);
                } else {
                    Serial.println("[GCS] LOI: Gui SET_TUNE that bai (Drone chua ket noi).");
                }
            } else {
                Serial.println("[GCS] LOI: Cu phap SET_TUNE sai! Dung: SET_TUNE,ParamID,Min,Max");
            }
        }
        else if (cmd == "SAVE_TUNE") {
            CommandPacket cmdPkg;
            cmdPkg.msgType = GCS_CMD;
            cmdPkg.cmdChar = 'W'; // 'W' = Write/Save tuning to NVS
            if (espNetwork.sendCommandPacket(cmdPkg)) {
                Serial.println("[GCS] Da gui lenh SAVE_TUNE den Drone!");
            } else {
                Serial.println("[GCS] LOI: Gui SAVE_TUNE that bai (Drone chua ket noi).");
            }
        }
        else if (cmd == "STOP_TUNE") {
            CommandPacket cmdPkg;
            cmdPkg.msgType = GCS_CMD;
            cmdPkg.cmdChar = 'x'; // 'x' = Stop tuning
            if (espNetwork.sendCommandPacket(cmdPkg)) {
                Serial.println("[GCS] Da gui lenh STOP_TUNE den Drone!");
            } else {
                Serial.println("[GCS] LOI: Gui STOP_TUNE that bai (Drone chua ket noi).");
            }
        }
        // ── AUTO MISSION (100% WIRELESS ESP-NOW) ────────────────────────────────
        else if (cmd == "WP_CLEAR") {
            MissionClearPacket pkt;
            pkt.msgType = MISSION_CLEAR_CMD;
            if (espNetwork.sendMissionClear(pkt)) {
                Serial.println("[GCS] Da gui lenh WP_CLEAR den Drone!");
            } else {
                Serial.println("[GCS] LOI: Gui WP_CLEAR that bai (Drone chua ket noi).");
            }
        }
        else if (cmd.startsWith("WP_SET,")) {
            MissionWpPacket pkt;
            pkt.msgType = MISSION_WP_SET;
            int parsed = sscanf(cmd.c_str(), "WP_SET,%hhu,%hhu,%hhu,%d,%d,%f,%f,%f",
                                &pkt.wpIndex, &pkt.totalWps, &pkt.action,
                                &pkt.lat_e7, &pkt.lon_e7, &pkt.alt_m,
                                &pkt.stayTime_s, &pkt.acceptanceRadius_m);
            if (parsed == 8) {
                if (espNetwork.sendMissionWpPacket(pkt)) {
                    Serial.printf("[GCS] Da gui WP_SET [%d/%d] den Drone!\n", pkt.wpIndex + 1, pkt.totalWps);
                } else {
                    Serial.printf("[GCS] LOI: Gui WP_SET [%d] that bai (Drone chua ket noi).\n", pkt.wpIndex + 1);
                }
            } else {
                Serial.println("[GCS] LOI: Cu phap WP_SET sai! Dung: WP_SET,idx,total,act,lat_e7,lon_e7,alt,stay,rad");
            }
        }
        else if (cmd.startsWith("WP_READ")) {
            uint8_t reqIdx = 0;
            sscanf(cmd.c_str(), "WP_READ,%hhu", &reqIdx); // Hỗ trợ chuẩn kéo từng điểm "WP_READ,0", "WP_READ,1",...
            MissionRequestPacket pkt;
            pkt.msgType = MISSION_REQUEST;
            pkt.wpIndex = reqIdx;
            if (!espNetwork.sendMissionRequest(pkt)) {
                Serial.println("[GCS] LOI: Gui WP_READ that bai (Drone chua ket noi).");
            }
        }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
}