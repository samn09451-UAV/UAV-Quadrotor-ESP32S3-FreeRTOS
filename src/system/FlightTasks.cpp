#include "FlightTasks.h"
#include "SensorManager.h"
#include "Calibration.h"
#include "ParamManager.h"
#include "../drivers/RC_Receiver.h"
#include "../drivers/EspNowManager.h"
#include "../config/Config.h"         
#include "../config/DebugUtils.h"     
#include "../control/Filters.h"
#include "../control/Ch6Tuner.h"

// Khởi tạo trạng thái hệ thống mức cơ bản 
SystemState state = {false, STABILIZE_MODE, 0.0f, false};

// Định nghĩa các biến toàn cục hệ thống
volatile bool isSystemArmed = false; 
volatile bool requireArmSwitchLow = false; // Bắt buộc gạt công tắc ARM về OFF trước khi ARM lại sau Failsafe/Auto-Disarm
float currentYaw = 0.0f;
bool request_recalib = false;
volatile bool pendingPidSave = false;  // lưu thông số PID sau khi tunning xong trên giao diện 
volatile bool pendingCh6SaveOnDisarm = false; // Ràng buộc 4: Chờ Disarm để ghi Flash NVS an toàn
volatile bool pendingGcsCalibAccel = false;  // Lưu thông số Calib của IMU, baro, mag
volatile bool pendingGcsCalibRc = false;   // Lưu thông số Calib của RC
volatile bool pendingGcsCalibCompass = false; // Lưu thông số Calib của la bàn (Mag)
volatile bool pendingParamRequest = false;  // thông số
volatile bool isImuStreaming = false;   // Bật chế độ streaming IMU lên giao diện 

// Quản lý chế độ bay 
FlightMode* activeFlightMode = &modeStabilize;

// -----------------------------------------------------------------
// HÀM 1: ĐỌC DỮ LIỆU ĐẦU VÀO
// -----------------------------------------------------------------
void readInputs(RCData &rcData, SystemData &sysData) {
    sensorManager.readData(sysData);
    rc.readRCData(rcData);
}

// -----------------------------------------------------------------
// HÀM 2: XỬ LÝ AN TOÀN, FAILSAFE VÀ LỆNH TỪ GCS
// -----------------------------------------------------------------
void processSafetyAndArming(const RCData &rcData, const SystemData &sysData) {
    // 1. Kiểm tra an toàn Failsafe (Mất sóng Tx)
    if (rcData.isFailsafe && isSystemArmed) {
        // Riêng khi đang bay ở chế độ AUTO_MISSION: Tự động quay về Home & Hạ cánh an toàn (RTL -> Land)
        if (state.flightMode == AUTO_MISSION_MODE && modeAutoMission.triggerFailsafeRTL()) {
            static uint32_t lastFsAutoMsg = 0;
            if (millis() - lastFsAutoMsg >= 3000) {
                lastFsAutoMsg = millis();
                DEBUG_PRINTLN("[FAILSAFE AUTO] Mat song RC khi bay Mission -> Tu bay ve Home & Ha canh!");
                espNetwork.sendGCSMessage(2, "FAILSAFE AUTO: Mat song RC -> Tu bay ve Home & Land!");
            }
        } else {
            // Các chế độ lái khác (Stabilize, AltHold, PosHold) hoặc Auto còn dưới đất: Ngắt động cơ tức thì như cũ
            isSystemArmed = false;
            state.isArmed = false;
            requireArmSwitchLow = true; // Chống tự quay lại cánh quạt khi sóng RC hồi phục nếu công tắc ARM vẫn đang gạt ON
            pendingPidSave = true; // Lưu giữ mức ga lơ lửng đã học được trước khi ngắt động cơ
            DEBUG_PRINTLN("[FAILSAFE] KICH HOAT! DA NGAT DONG CO (DISARM) TU DONG!");
            espNetwork.sendGCSMessage(3, "FAILSAFE! DA NGAT DONG CO!");
        }
    } else if (!rcData.isFailsafe && modeAutoMission.isFailsafeRTLActive()) {
        modeAutoMission.clearFailsafeRTL();
        espNetwork.sendGCSMessage(1, "RC KHOI PHUC SONG! Phi cong co the tiep tuc giam sat.");
    }

    // 2. Chạy lệnh hiệu chuẩn tĩnh khi Drone đang ở chế độ khóa (DISARM)
    if (!isSystemArmed) {
        // Chỉ mở khóa lại quyền ARM & mở chốt LANDED khi phi công thực sự gạt công tắc ARM về OFF (< 1300us)
        if (!rcData.isFailsafe && rcData.arm < 1300) {
            requireArmSwitchLow = false;
            modeAutoMission.unlockLanded();
        }

        if (pendingGcsCalibAccel) {
            pendingGcsCalibAccel = false;
            if (taskImuHandle) vTaskSuspend(taskImuHandle);
            Calibration::runGyroCalib(imu, prefs);
            Calibration::runAccelCalib(imu, prefs);
            if (taskImuHandle) vTaskResume(taskImuHandle);
            // Giữ nguyên góc Yaw của la bàn, chỉ yêu cầu ESEKF cân lại mốc phẳng Roll/Pitch
            request_recalib = true;
            state.requestRecalib = true;
        }
        if (pendingGcsCalibCompass) {
            pendingGcsCalibCompass = false;
            if (taskI2cHandle) vTaskSuspend(taskI2cHandle);
            Calibration::runCompassCalib(compass, prefs);
            if (taskI2cHandle) vTaskResume(taskI2cHandle);
            espNetwork.sendGCSMessage(0, "Calib xong! Dat Drone nam yen xuong ban...");
            vTaskDelay(pdMS_TO_TICKS(1500));
            request_recalib = true;
            state.requestRecalib = true;
        }
        if (pendingGcsCalibRc) {
            pendingGcsCalibRc = false;
            if (taskRcHandle) vTaskSuspend(taskRcHandle);
            rc.runCalibration();
            if (taskRcHandle) vTaskResume(taskRcHandle);
        }

        // Kiểm tra lệnh ARM (Mở khóa) từ phi công
        if (rcData.arm > 1500 && !rcData.isFailsafe) {
            if (requireArmSwitchLow) {
                static uint32_t lastArmLockWarn = 0;
                if (millis() - lastArmLockWarn > 2000) {
                    lastArmLockWarn = millis();
                    Serial.println("[ARM SAFETY] Hay gat cong tac ARM ve OFF truoc khi mo khoa lai!");
                    espNetwork.sendGCSMessage(1, "PreArm: Gat cong tac ARM ve OFF truoc!");
                }
            } else if (pendingPidSave || pendingParamSave || missionManager.isNvsBusy()) {
                static uint32_t lastNvsBusyWarn = 0;
                if (millis() - lastNvsBusyWarn > 1000) {
                    lastNvsBusyWarn = millis();
                    Serial.println("[ARM SAFETY] Dang luu Flash NVS, vui long cho 1 giay!");
                    espNetwork.sendGCSMessage(1, "PreArm: Dang luu Flash NVS, cho 1s!");
                }
            } else if (rcData.throttle >= 1050) {
                static uint32_t lastWarn = 0;
                if (millis() - lastWarn > 1000) {
                    lastWarn = millis();
                    Serial.printf("[ARM SAFETY] Khong the ARM! Tay ga o %.0f us (Yeu cau < 1050 us)\n", rcData.throttle);
                    espNetwork.sendGCSMessage(1, "PreArm: Ha can ga < 1050 (Hien tai: %.0f)", rcData.throttle);
                }
            } else {
                isSystemArmed = true;
                state.isArmed = true;
                fc.resetPID();
                altHold.resetController(); // Xả sạch I-term độ cao khi ARM

                // [CHUẨN ARDUPILOT]: CHỐT CỨNG MỐC HOME CHỈ KHI GPS ĐẠT CHUẨN 3D-FIX (>=6 sats, HDOP < 2.5)
                const bool gpsReadyAtArm = (sysData.gpsNumSV   >= POSHOLD_MIN_SATS) &&
                                           (sysData.gpsFixMode >= POSHOLD_MIN_FIX)  &&
                                           (sysData.gpsDOP     >  0.01f)            &&
                                           (sysData.gpsDOP     <  POSHOLD_MAX_HDOP) &&
                                           (sysData.latitude   != 0.0 && sysData.longitude != 0.0);
                if (gpsReadyAtArm) {
                    posHold.setHome(sysData.latitude, sysData.longitude);
                    kalman2D_PosX.reset();
                    kalman2D_PosY.reset();
                    espNetwork.sendGCSMessage(0, "ARM: Chot Home (%d Sats, HDOP=%.1f)",
                                              sysData.gpsNumSV, sysData.gpsDOP);
                } else {
                    posHold.resetHome();
                    kalman2D_PosX.reset();
                    kalman2D_PosY.reset();
                    espNetwork.sendGCSMessage(1, "ARM: GPS chua 3D-Fix (%d Sats, HDOP=%.1f), KHONG chot Home!",
                                              sysData.gpsNumSV, sysData.gpsDOP);
                }

                DEBUG_PRINTLN("[ARM] KICH HOAT DONG CO THANH CONG!");
                espNetwork.sendGCSMessage(0, "ARM: DONG CO DA MO KHOA!");
            }
        }
    } else {
        // Chủ động khóa động cơ (Disarm) từ công tắc tay cầm (chỉ xét khi có sóng RC thật, tránh giá trị giả 1000us lúc Failsafe Auto RTL)
        if (!rcData.isFailsafe && rcData.arm < 1300) {
            isSystemArmed = false;
            state.isArmed = false;
            altHold.resetController(); // Xả sạch I-term độ cao khi DISARM
            pendingPidSave = true; // Lưu giữ mức ga lơ lửng đã học được vào Flash NVS khi khóa động cơ
            if (pendingCh6SaveOnDisarm) {
                pendingCh6SaveOnDisarm = false;
                DEBUG_PRINTLN("[TUNE] Disarm: Tu dong luu thong so PID vua Tune vao Flash NVS an toan!");
                espNetwork.sendGCSMessage(0, "TUNE: Da tu dong ghi Flash NVS khi Disarm!");
            }
            DEBUG_PRINTLN("[DISARM] DA KHOA AN TOAN!");
            espNetwork.sendGCSMessage(0, "DISARM: DA KHOA AN TOAN!");
        }
    }
}

// -----------------------------------------------------------------
// HÀM 3: BỘ LỌC VÀ ƯỚC LƯỢNG TRẠNG THÁI GÓC & ĐỘ CAO
// -----------------------------------------------------------------
void estimateAttitudeAndAltitude(const SystemData &sysData, float dt, float &roll_out, float &pitch_out) {
    // 3 bộ lọc LPF PT1 gia tốc kế (55Hz) triệt tiêu rung động cơ học
    static LowPassFilterPT1 accelFilterX;
    static LowPassFilterPT1 accelFilterY;   
    static LowPassFilterPT1 accelFilterZ;

    // Kiểm tra yêu cầu căn chỉnh lại (Recalibrate)
    if (request_recalib) {
        altHold.requestRecalibrate();
        accelFilterX.reset();
        accelFilterY.reset();
        accelFilterZ.reset();
        // Căn chỉnh lại tức thì mốc phẳng 0 độ cho bộ lọc ESEKF với Bias Accel mới
        ekf.initAttitude(sysData.accelX, sysData.accelY, sysData.accelZ,
                         sysData.magX, sysData.magY, sysData.magZ, 0.0f);
        request_recalib = false;
        state.requestRecalib = false;
        DEBUG_PRINTLN("[ESEKF] Da can bang lai mat phang 0 do sau khi Calib!");
    }


    // 1. BƯỚC PREDICT (NavEKF3 Step 1) — Tích phân Gyro vào Quaternion hệ FLU tay phải (+Yaw = CCW = -gyroZ)
    //    Giữ nguyên quy ước +Yaw = CW ở ngoài (PID / RC / La bàn / Mission), chỉ đổi dấu Z ở biên ESEKF
    ekf.predict(sysData.gyroX * DEG_TO_RAD,
                sysData.gyroY * DEG_TO_RAD,
                -sysData.gyroZ * DEG_TO_RAD,
                dt);

    // 2. BƯỚC LỌC THÔNG THẤP GIA TỐC KẾ (LPF PT1 55Hz) — Triệt tiêu rung động cơ
    //    Giống hệt cơ chế của AttitudeEstimator cũ, giúp vector gia tốc phẳng mượt,
    //    không bị gai rung làm nhảy vượt ngưỡng accelGate (1.4g) của ESEKF.
    accelFilterX.setCutoffFrequency(ACCEL_CUTOFF_FREQ, dt);
    accelFilterY.setCutoffFrequency(ACCEL_CUTOFF_FREQ, dt);
    accelFilterZ.setCutoffFrequency(ACCEL_CUTOFF_FREQ, dt);

    float ax = accelFilterX.update(sysData.accelX);
    float ay = accelFilterY.update(sysData.accelY);
    float az = accelFilterZ.update(sysData.accelZ);

    // BƯỚC UPDATE ACCEL — Sửa Roll & Pitch qua vector trọng lực ĐÃ LỌC 
    ekf.updateAccel(ax, ay, az);

    // 3. BƯỚC UPDATE MAG — Sửa Yaw từ la bàn (chỉ chạy khi mẫu I2C hợp lệ, chống khóa góc giả khi đứt dây)
    if (sysData.magValid) {
        ekf.updateMag(sysData.magX, sysData.magY, sysData.magZ,
                      sysData.gyroZ,          // Gyro Z (deg/s) cho Spin Gate (dùng fabsf)
                      sysData.magTimestamp);  // Timestamp ms cho Rate Limiter
    }

    // 4. Trích xuất góc Euler đầu ra từ Quaternion ESEKF (yaw_flu là CCW -> đổi lại CW bằng -yaw_flu)
    float yaw_flu = 0.0f;
    ekf.getEulerDeg(roll_out, pitch_out, yaw_flu);

    // 5. Áp dụng Từ thiên (Magnetic Declination) — chỉ cộng ở tầng ngoài,
    //    KHÔNG truyền vào initAttitude() để tránh cộng đôi (dùng PM_MAG_DECLINATION để đổi được từ GCS)
    currentYaw = -yaw_flu + PM_MAG_DECLINATION;
    if (currentYaw >  180.0f) currentYaw -= 360.0f;
    if (currentYaw < -180.0f) currentYaw += 360.0f;
    state.currentYaw = currentYaw;

    // 6. Chuyển đổi Gia tốc từ Hệ Thân máy bay (Body Frame) sang Hệ Trái Đất (NED Frame)
    // ----------------------------------------------------------------------------------
    // Đổi các góc Attitude từ Độ (Deg) sang Radian để nạp vào các hàm lượng giác sinf/cosf
    float rollRad  = roll_out  * (PI / 180.0f);
    float pitchRad = pitch_out * (PI / 180.0f);
    float yawRad   = currentYaw * (PI / 180.0f);

    // Dùng gia tốc 3 trục ax, ay, az ĐÃ LỌC LPF PT1 ở trên (thay vì dùng thô)
    // giúp lực đẩy thẳng đứng accZ_Earth và raw_accelZ của AltHold cực kỳ êm và chính xác.

    // Cache kết quả sin/cos vào biến tạm để tối ưu hóa CPU ESP32-S3 (tránh tính lại sin/cos nhiều lần)
    float cRoll = cosf(rollRad),   sRoll = sinf(rollRad);
    float cPitch = cosf(pitchRad), sPitch = sinf(pitchRad);
    float cYaw = cosf(yawRad),     sYaw = sinf(yawRad);

    // --- BƯỚC 6A: TÍNH GIA TỐC ĐỘNG HỌC TRONG HỆ THÂN NGANG (BODY LEVEL FRAME) ---
    // Khi đứng yên ở mọi góc nghiêng (ax = -sinP, ay = cosP*sinR, az = cosP*cosR):
    //   -> accelBodyFwd = 0.0 m/s² và accelBodyRight = 0.0 m/s² (Khử 100% trọng lực)
    // Khi đang bay trên không (ax ≈ 0, ay ≈ 0, az ≈ +1.0g):
    //   -> Chúi mũi (Pitch > 0)    : accelBodyFwd   = +g * cosR * sinP > 0 (Bay Tiến)
    //   -> Nghiêng phải (Roll > 0) : accelBodyRight = +g * sinR        > 0 (Bay Phải)
    float accelBodyFwd   = (cPitch * ax + sRoll * sPitch * ay + cRoll * sPitch * az) * 9.81f;
    float accelBodyRight = (-cRoll * ay + sRoll * az) * 9.81f;

    // --- BƯỚC 6B: XOAY TỪ HỆ THÂN NGANG SANG HỆ TRÁI ĐẤT (NED: BẮC / ĐÔNG) ---
    // Đồng bộ ma trận xoay 2D sang hệ NED (Bắc / Đông)
    float accelNorth = accelBodyFwd * cYaw - accelBodyRight * sYaw;
    float accelEast  = accelBodyFwd * sYaw + accelBodyRight * cYaw;

    // Gia tốc hướng THẲNG ĐỨNG (Up/Z Earth): Trừ đi 1.0g trọng lực Trái Đất
    float accZ_Earth = -sPitch * ax + sRoll * cPitch * ay + cRoll * cPitch * az;
    float raw_accelZ = (accZ_Earth - 1.0f) * 9.81f; // m/s² (Dương = Leo lên)

    // Cập nhật bộ lọc Kalman 2D Altitude dung hợp Lidar MT-06 (đúng lidarTimestamp) + Áp kế BMP388 + IMU 3D
    altHold.updateEstimation(raw_accelZ, sysData.altitudeBaro, sysData.baroTimestamp, dt, isSystemArmed,
                             sysData.lidarAltitude, sysData.lidarValid, sysData.lidarTimestamp,
                             roll_out, pitch_out);

    // Dự báo Kalman 2D Position mặt phẳng ngang (500Hz)
    kalman2D_PosX.predict(accelNorth, dt);
    kalman2D_PosY.predict(accelEast, dt);

    // ── Cập nhật Kalman 2D bằng GPS khi có dữ liệu mới và ĐẠT CHUẨN 3D-FIX ──
    static uint32_t lastGpsTs = 0;

    if (sysData.gpsTimestamp != lastGpsTs) {
        lastGpsTs = sysData.gpsTimestamp;

        // Tiêu chuẩn an toàn GPS: >= 6 vệ tinh, 3D-Fix, 0.01 < HDOP < 2.5
        bool gpsReady = (sysData.gpsNumSV   >= POSHOLD_MIN_SATS) &&
                        (sysData.gpsFixMode >= POSHOLD_MIN_FIX)  &&
                        (sysData.gpsDOP     >  0.01f)            &&
                        (sysData.gpsDOP     <  POSHOLD_MAX_HDOP) &&
                        (sysData.latitude   != 0.0 && sysData.longitude != 0.0);

        if (gpsReady) {
            if (!isSystemArmed) {
                // [CHUẨN ARDUPILOT]: Khi chưa ARM (dưới đất), liên tục cập nhật Home theo GPS mới nhất
                posHold.setHome(sysData.latitude, sysData.longitude);
                kalman2D_PosX.reset();
                kalman2D_PosY.reset();
            } else if (!posHold.isHomeSet()) {
                // Nếu ARM sớm dưới đất trước khi có 3D-Fix: cho phép chốt Home 1 lần duy nhất khi vẫn ở mặt đất
                if (rc.getThrottle() < 1150.0f && altHold.getEstimatedAltitude() < 0.35f) {
                    posHold.setHome(sysData.latitude, sysData.longitude);
                    kalman2D_PosX.reset();
                    kalman2D_PosY.reset();
                    espNetwork.sendGCSMessage(0, "GPS 3D-Fix: Da chot Home duoi dat (%d Sats, HDOP=%.1f)",
                                              sysData.gpsNumSV, sysData.gpsDOP);
                }
            } else {
                // ĐANG BAY (ARMED) & ĐÃ CÓ HOME: bơm vị trí (và Doppler nếu có UBX) vào Kalman 2D
                float gpsN = 0.0f, gpsE = 0.0f;
                posHold.getLocalPosition(sysData.latitude, sysData.longitude, gpsN, gpsE);
                kalman2D_PosX.update(gpsN, sysData.gpsVelocityN, sysData.gpsVelValid);
                kalman2D_PosY.update(gpsE, sysData.gpsVelocityE, sysData.gpsVelValid);
            }
        }
    }

    sensorManager.updateKalmanPosition(kalman2D_PosX.getPosition(), kalman2D_PosY.getPosition()); // Cập nhật Kalman 2D vào SensorManager
}

// -----------------------------------------------------------------
// HÀM 4: XUẤT XUNG ĐIỀU KHIỂN RA ĐỘNG CƠ (ESC)
// -----------------------------------------------------------------
void writeEscOutputs(const FlightController &fc, bool armed) {
    auto writeESC = [](uint8_t pin, float us) {
        uint32_t duty = (uint32_t)(us * 6.5536f);
        ledcWrite(pin, duty);
    };

    if (armed) {
        writeESC(MOTOR1_PIN, fc.motor1);
        writeESC(MOTOR2_PIN, fc.motor2);
        writeESC(MOTOR3_PIN, fc.motor3);
        writeESC(MOTOR4_PIN, fc.motor4);
    } else {
        // Mức ga đáy an toàn khi bị Disarm     
        writeESC(MOTOR1_PIN, 1001.0f);
        writeESC(MOTOR2_PIN, 1001.0f);
        writeESC(MOTOR3_PIN, 1001.0f);
        writeESC(MOTOR4_PIN, 1001.0f);
    }
}

// -----------------------------------------------------------------
// CÁC NHIỆM VỤ CHẠY THỜI GIAN THỰC (FreeRTOS Tasks)
// -----------------------------------------------------------------
void handleSerialCommands() { 
    if (Serial.available() > 0) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim(); 
        if (cmd == "c" || cmd == "C") {
            if (rc.getThrottle() < 1050 && !isSystemArmed) {
                pendingGcsCalibAccel = true;
            } else {
                DEBUG_PRINTLN("\n[WARNING] KHONG THE CALIB! Keo ga ve day va DISARM!");
            }
        }
        else if (cmd == "r" || cmd == "R") {
            if (!isSystemArmed) {
                pendingGcsCalibRc = true;
            } else {
                DEBUG_PRINTLN("\n[WARNING] KHONG THE CALIB TAY CAM! DISARM truoc!");
            }
        }
        else if (cmd == "m" || cmd == "M") {
            if (!isSystemArmed) {
                pendingGcsCalibCompass = true;
            } else {
                DEBUG_PRINTLN("\n[WARNING] KHONG THE CALIB LA BAN! DISARM truoc!");
            }
        }
        else if (cmd == "GET_PARAMS") {
            uint8_t total = getParamCount();
            char pName[20];
            float pVal;
            for (uint8_t i = 0; i < total; i++) {
                if (getParamByIndex(i, pName, &pVal)) {
                    Serial.printf("PARAM,%s,%.7g\n", pName, pVal);
                }
            }
            Serial.println("PARAM_END");
        }
        else if (cmd.startsWith("SET_PARAM,")) {
            char nameBuf[20] = "";
            float val = 0.0f;
            int parsed = sscanf(cmd.c_str(), "SET_PARAM,%19[^,],%f", nameBuf, &val);
            if (parsed == 2) {
                if (setParamByName(nameBuf, val)) {
                    pendingParamApply = true;
                    pendingParamSave  = true;
                    Serial.printf("[DRONE] Da cap nhat RAM: %s = %.4f (Ghi Flash an toan khi DISARM)\n", nameBuf, val);
                }
            }
        }
        else if (cmd == "STREAM_IMU_ON") {
            isImuStreaming = true;
        }
        else if (cmd == "STREAM_IMU_OFF") {
            isImuStreaming = false;
        }
        // ── LỆNH TUNING NÚM XOAY CH6 (ARDUPILOT STYLE) ──────────────────────────
        else if (cmd.startsWith("SET_TUNE,")) {
            int paramId = 0;
            float minVal = 0.0f, maxVal = 0.0f;
            int parsed = sscanf(cmd.c_str(), "SET_TUNE,%d,%f,%f", &paramId, &minVal, &maxVal);
            if (parsed == 3) {
                RCData rcd;
                rc.readRCData(rcd);
                ch6Tuner.setTuneConfig((uint8_t)paramId, minVal, maxVal, rcd.ch6PWM);
                Serial.printf("[TUNE] Nhan SET_TUNE: Param=%d (%s), Min=%.4f, Max=%.4f (Soft-Pickup dang khoa, xoay num >15us de bat dau)\n",
                              paramId, Ch6Tuner::getParamNameById(paramId), minVal, maxVal);
                espNetwork.sendGCSMessage(0, "TUNE: Chon %s, xoay num >15us de bat dau", Ch6Tuner::getParamNameById(paramId));
            }
        }
        else if (cmd == "SAVE_TUNE") {
            // Ràng buộc 4: Chống treo CPU khi lưu Flash NVS lúc đang bay
            if (!isSystemArmed) {
                ch6Tuner.disable();
                pendingPidSave = true;
                Serial.println("[TUNE] DISARMED: Da chot va luu PID vao Flash NVS thanh cong!");
                espNetwork.sendGCSMessage(0, "TUNE: Da luu vao Flash NVS thanh cong!");
            } else {
                ch6Tuner.disable();
                pendingCh6SaveOnDisarm = true;
                Serial.println("[TUNE] ARMED: Da chot PID trong RAM, se tu dong ghi Flash ngay khi Disarm!");
                espNetwork.sendGCSMessage(0, "TUNE: Da chot RAM, se tu dong ghi Flash khi Disarm!");
            }
        }
        else if (cmd == "STOP_TUNE") {
            ch6Tuner.disable();
            Serial.println("[TUNE] Da tat tuning CH6!");
            espNetwork.sendGCSMessage(0, "TUNE: Da tat tuning CH6");
        }
    }
}

void Task_ReadIMU(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint8_t samplePhase = 0;
    ICM20602_Data prevSample = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1)); // Chu kỳ cứng 1000Hz trên Core 1 (không bị Wi-Fi chen ngang)

        ICM20602_Data curSample = imu.readAll();

        if (samplePhase == 0) {
            prevSample = curSample;
            sensorManager.updateIMU(curSample.accelX, curSample.accelY, curSample.accelZ,
                                    curSample.gyroX,  curSample.gyroY,  curSample.gyroZ,
                                    millis());
            samplePhase = 1;
        } else {
            // Tận dụng trọn vẹn 100% cả 2 mẫu 1000Hz (trung bình chống răng cưa 2 mẫu trong cửa sổ 2ms,
            // bảo toàn nguyên vẹn đáp ứng pha DLPF phần cứng 176Hz, giảm nhiễu trắng căn 2 lần!)
            sensorManager.updateIMU(0.5f * (prevSample.accelX + curSample.accelX),
                                    0.5f * (prevSample.accelY + curSample.accelY),
                                    0.5f * (prevSample.accelZ + curSample.accelZ),
                                    0.5f * (prevSample.gyroX  + curSample.gyroX),
                                    0.5f * (prevSample.gyroY  + curSample.gyroY),
                                    0.5f * (prevSample.gyroZ  + curSample.gyroZ),
                                    millis());
            samplePhase = 0;

            // Đánh thức đồng bộ Task_FlightControl ở đúng nhịp 500Hz (không cộng dồn hàng đợi)
            if (taskFcHandle != NULL) {
                xTaskNotify(taskFcHandle, 1, eSetValueWithOverwrite);
            }
        }
    }
}

void Task_ReadI2C_Sensors(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t cycle = 0; // Bộ đếm chu kỳ để phân chia tần số đọc cảm biến

    while (1) {
        // ─── 1. LUÔN ĐỌC: La bàn QMC5883P ở chu kỳ 10ms (100Hz) ───
        QMC5883P_Data magData = compass.readCalibrated();
        sensorManager.updateCompass(magData.x, magData.y, magData.z, millis(), magData.valid);

        // ─── 2. CHỈ ĐỌC KHI CYCLE CHẴN: Áp kế BMP388 ở chu kỳ 20ms (50Hz) ───
        if (cycle % 2 == 0) {
            float alt_m = 0.0f;
            if (baro.readAltitude(alt_m)) {
                sensorManager.updateBaro(alt_m, millis());
            }
        }

        cycle++; // Tăng bộ đếm chu kỳ
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10)); // 100Hz
    }
}

void Task_ReadRC(void *pvParameters) {
    // Xả sạch rác UART tích tụ trong 5s setup
    while (Serial1.available()) Serial1.read();

    static uint32_t lastCrsfAttSend   = 0;
    static uint32_t lastCrsfVarioSend = 0;
    static uint32_t lastCrsfModeSend  = 0;

    while (1) {
        rc.update();

        // ── CRSF TELEMETRY VỀ TX15 ──
        // Đặt ngay tại Task_ReadRC (Priority 4, 250Hz, cùng thread Serial1):
        // 1. Tuyệt đối không xung đột tài nguyên UART Serial1 với các task khác
        // 2. Không bị ảnh hưởng bởi kết nối Wi-Fi/ESP-NOW tới GCS Laptop
        // 3. Hoạt động tức thì 100% ngay khi bật nguồn (kể cả DISARM lẫn ARMED)
        if (rc.getTotalPackets() > 0) {
            uint32_t nowMs = millis();

            // Attitude 50Hz (20ms) → Chân trời ảo trên TX15 mượt mà, phản ứng tức thì
            if (nowMs - lastCrsfAttSend >= 20) {
                lastCrsfAttSend = nowMs;
                SystemData sys;
                if (sensorManager.readData(sys)) {
                    rc.sendAttitude(sys.estimatedRoll,
                                    sys.estimatedPitch,
                                    sys.estimatedYaw);
                }
            }

            // Vario 10Hz (100ms) → Tốc độ leo đứng VSpd
            if (nowMs - lastCrsfVarioSend >= 100) {
                lastCrsfVarioSend = nowMs;
                rc.sendVario(altHold.getEstimatedVelocity());
            }

            // Flight Mode + GPS 5Hz (200ms) → Chế độ bay, Tốc độ, Độ cao tương đối, Vệ tinh
            if (nowMs - lastCrsfModeSend >= 200) {
                lastCrsfModeSend = nowMs;
                SystemData sys;
                sensorManager.readData(sys);

                const char* modeStr = "STAB";
                if (state.flightMode == ALTITUDE_HOLD_MODE) modeStr = "ALTH";
                if (state.flightMode == POSITION_HOLD_MODE) modeStr = "POSH";
                if (state.flightMode == AUTO_MISSION_MODE) modeStr = "AUTO";
                rc.sendFlightMode(modeStr);

                float gndSpd = sqrtf(
                    sys.gpsVelocityN * sys.gpsVelocityN +
                    sys.gpsVelocityE * sys.gpsVelocityE
                ) * 3.6f;

                float heading = sys.estimatedYaw < 0.0f
                                ? sys.estimatedYaw + 360.0f
                                : sys.estimatedYaw;

                rc.sendGps(sys.latitude, sys.longitude,
                           gndSpd, heading,
                           sys.estimatedAltitude, (uint8_t)sys.gpsNumSV);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(4)); // CRSF: poll 250Hz
    }
}


void switchFlightMode(FlightMode* newMode) {
    if (activeFlightMode != newMode) {
        activeFlightMode->exitMode();
        activeFlightMode = newMode;

        // Khóa ngay hướng hiện tại và xả sạch I-term tồn đọng khi đổi mode (Bumpless Transfer)
        fc.syncYawTarget(currentYaw, true);

        activeFlightMode->setupMode();
    }
}

void Task_FlightControl(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    SystemData sysData; 
    RCData rcData = {0.0f, 0.0f, 0.0f, 1000.0f, 1000.0f, 1000.0f, true}; 
    uint32_t lastTime = micros(); 

    // ── ESEKF COLD-START: Đợi cảm biến ổn định rồi căn chỉnh tư thế ban đầu ──
    // Chờ chủ động cho đến khi Task_ReadI2C_Sensors điền đủ dữ liệu La bàn vào SensorManager (tối đa 2s)
    uint32_t waitColdStart = millis();
    while (millis() - waitColdStart < 2000) {
        sensorManager.readData(sysData);
        float magNorm = sqrtf(sysData.magX * sysData.magX + 
                              sysData.magY * sysData.magY + 
                              sysData.magZ * sysData.magZ);
        if (magNorm > 50.0f) {
            break; // Cảm biến la bàn đã có dữ liệu từ trường thực tế (> 50 LSB)
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    // Căn chỉnh Quaternion từ Accel (Roll/Pitch) và Mag (Yaw) thực tế khi khởi động
    // declination = 0.0f vì MAG_DECLINATION_DEG sẽ được cộng ở tầng estimateAttitudeAndAltitude
    ekf.initAttitude(sysData.accelX, sysData.accelY, sysData.accelZ,
                     sysData.magX,   sysData.magY,   sysData.magZ,
                     0.0f);
    DEBUG_PRINTLN("[ESEKF] Cold-start initAttitude() hoan tat. ESEKF san sang bay!");
    ulTaskNotifyTake(pdTRUE, 0); // Xóa sạch thông báo tồn đọng trong thời gian chờ Cold-start
    lastTime = micros(); // Reset timer sau khi đã chờ

    while (1) {
        // Chờ xung đồng bộ 500Hz từ Task_ReadIMU trên cùng Core 1 (timeout an toàn 3ms phòng trường hợp IMU tạm dừng khi Calib)
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(3));

        // 0. Áp dụng tham số mới vào các bộ lọc ngay trên Core 1 (0% xung đột bộ nhớ xuyên nhân)
        if (pendingParamApply) {
            pendingParamApply = false;
            applyParams();
        }

        // 1. Đọc dữ liệu thô tích hợp
        readInputs(rcData, sysData);

        // 2. Tính dt chu kỳ
        uint32_t now = micros();
        float dt = (now - lastTime) / 1000000.0f;
        lastTime = now;
        if (dt > 0.05f || dt <= 0.0f) dt = 0.002f; 

        // 3. Xử lý Arming, Failsafe và Calibration
        processSafetyAndArming(rcData, sysData);

        // ── RÀNG BUỘC 3: Cập nhật Ch6Tuner ở tần số 50Hz (chia 10 từ 500Hz) ──
        static uint8_t ch6DivCounter = 0;
        static uint32_t lastTuneFeedbackTime = 0;
        ch6DivCounter++;
        if (ch6DivCounter >= 10) {
            ch6DivCounter = 0;
            // Ràng buộc 1 & 2: Update với soft-pickup, deadband và kiểm tra failsafe
            bool changed = ch6Tuner.update(rcData.ch6PWM, rcData.isFailsafe);
            uint32_t nowMs = millis();
            // Ràng buộc 3: Tần suất gửi phản hồi tối đa 10Hz (>= 100ms) khi có thay đổi thực sự
            if (changed && (nowMs - lastTuneFeedbackTime >= 100)) {
                lastTuneFeedbackTime = nowMs;
                espNetwork.sendGCSMessage(0, "[TUNE],%d,%.4f,%u",
                                          (int)ch6Tuner.getType(),
                                          ch6Tuner.getCurrentValue(),
                                          rcData.ch6PWM);
                Serial.printf("[TUNE],%d,%.4f,%u\n",
                              (int)ch6Tuner.getType(),
                              ch6Tuner.getCurrentValue(),
                              rcData.ch6PWM);
            }
        }

        // 4. Lọc Kalman góc và tính toán Z-accel
        float Roll_kalman = 0.0f;
        float Pitch_kalman = 0.0f;
        estimateAttitudeAndAltitude(sysData, dt, Roll_kalman, Pitch_kalman);

        // 5. Quản lý chuyển đổi Mode dựa trên công tắc từ tay cầm RC
        // Ch7 (3 nấc):
        // 988us  (< 1300us) : STABILIZE      - Bay tự do tay
        // 1500us (1300-1700): ALT HOLD       - Giữ độ cao Áp kế
        // 2000us (> 1700us) : POS HOLD 3D   - Giữ vị trí GPS
        // Ch8 (Công tắc Auto):
        // 2000us (> 1700us) : AUTO MISSION  - Bay tự động theo nhiệm vụ
        // Cơ chế Pilot Override: Gạt Ch8 về OFF hoặc gạt đổi vị trí công tắc Ch7 (> 200us) -> Tức khắc thoát AUTO!
        FlightModeType previousMode = state.flightMode;

        static bool lastCh8State = false;
        static int lastCh7Mode = -1;
        static bool autoActive = false;

        bool ch8IsOn = (rcData.ch8 > 1750.0f);
        int currentCh7Mode = (rcData.mode < 1300.0f) ? 0 : ((rcData.mode < 1700.0f) ? 1 : 2);

        // Khởi tạo lần đầu: Nếu bật nguồn mà Ch8 đang ON sẵn -> TUYỆT ĐỐI KHÔNG tự vào Auto
        if (lastCh7Mode == -1 && !rcData.isFailsafe) {
            lastCh7Mode = currentCh7Mode;
            lastCh8State = ch8IsOn;
            autoActive = false; // Luôn đảm bảo an toàn khi khởi động
        }

        // Chỉ cập nhật chuyển công tắc khi có sóng RC thật (tránh giá trị giả 1000us lúc Failsafe cắt ngang Auto RTL)
        if (!rcData.isFailsafe && lastCh7Mode != -1) {
            // a. Kích hoạt Cạnh lên (Rising Edge Trigger): Chỉ bật khi gạt từ OFF lên ON
            if (ch8IsOn && !lastCh8State) {
                if (!modeAutoMission.isLandedLocked()) {
                    autoActive = true;
                    lastCh7Mode = currentCh7Mode;
                } else {
                    DEBUG_PRINTLN("[MODE] Tu choi bay: Drone dang khoa LANDED! Can DISARM hoac gat Ch8 OFF de reset.");
                    espNetwork.sendGCSMessage(1, "Canh bao: Drone dang khoa LANDED! Gat Ch8 OFF de reset.");
                }
            }
            // b. Tắt Auto khi gạt Ch8 về OFF
            else if (!ch8IsOn && lastCh8State) {
                autoActive = false;
                modeAutoMission.unlockLanded(); // Reset cờ khóa tiếp đất
            }
            // c. Pilot Override khẩn cấp: Gạt đổi nấc Ch7 khi đang Auto -> Thoát Auto ngay!
            else if (autoActive && (currentCh7Mode != lastCh7Mode)) {
                autoActive = false;
                modeAutoMission.unlockLanded();
                DEBUG_PRINTLN("[MODE] Pilot Override tu Ch7: Da thoat AUTO ngay lap tuc!");
            }

            lastCh8State = ch8IsOn;
            lastCh7Mode = currentCh7Mode;
        }

        // Phân phối chế độ bay
        if (autoActive) {
            // Chế độ bay tự động AUTO MISSION (Gạt bật công tắc Ch8)
            switchFlightMode(&modeAutoMission);
            state.flightMode = AUTO_MISSION_MODE;
            if (previousMode != AUTO_MISSION_MODE) {
                espNetwork.sendGCSMessage(0, "MODE: BAY TU DONG (AUTO MISSION)");
                DEBUG_PRINTLN("[MODE] Da chuyen sang BAY TU DONG (AUTO MISSION)");
            }
        } else if (currentCh7Mode == 0) {
            switchFlightMode(&modeStabilize);
            state.flightMode = STABILIZE_MODE;
            if (previousMode != STABILIZE_MODE) {
                espNetwork.sendGCSMessage(0, "MODE: TU DO (STABILIZE)");
                DEBUG_PRINTLN("[MODE] Da chuyen sang TU DO (STABILIZE)");
            }
        } else if (currentCh7Mode == 1) {
            switchFlightMode(&modeAltHold);
            state.flightMode = ALTITUDE_HOLD_MODE;
            if (previousMode != ALTITUDE_HOLD_MODE) {
                espNetwork.sendGCSMessage(0, "MODE: GIU DO CAO (ALT HOLD)");
                DEBUG_PRINTLN("[MODE] Da chuyen sang GIU DO CAO (ALT HOLD)");
            }
        } else {
            switchFlightMode(&modePosHold);
            state.flightMode = POSITION_HOLD_MODE;
            if (previousMode != POSITION_HOLD_MODE) {
                espNetwork.sendGCSMessage(0, "MODE: GIU VI TRI (POS HOLD 3D)");
                DEBUG_PRINTLN("[MODE] Da chuyen sang GIU VI TRI (POS HOLD 3D)");
            }
        }

        // 6. Chạy thuật toán điều khiển của Mode đang hoạt động
        if (isSystemArmed) {
            // Lấy Gyro Bias ước lượng từ ESEKF (FLU rad/s) rồi chuyển về deg/s (đổi dấu Z về CW) & kẹp biên ±10 deg/s
            float bx_dps = 0.0f, by_dps = 0.0f, bz_dps = 0.0f;
            {
                float bx_r, by_r, bz_r;
                ekf.getGyroBias(bx_r, by_r, bz_r);
                bx_dps = constrain(bx_r  * (180.0f / PI), -10.0f, 10.0f);
                by_dps = constrain(by_r  * (180.0f / PI), -10.0f, 10.0f);
                bz_dps = constrain(-bz_r * (180.0f / PI), -10.0f, 10.0f);
            }
            // Nạp Gyro đã trừ Bias vào bộ điều khiển PID (tốc độ góc thực, không trôi)
            activeFlightMode->run(rcData, Roll_kalman, Pitch_kalman, 
                                  sysData.gyroX - bx_dps,
                                  sysData.gyroY - by_dps,
                                  sysData.gyroZ - bz_dps, dt);
            writeEscOutputs(fc, isSystemArmed);
        } else {
            writeEscOutputs(fc, false); // Khóa an toàn động cơ ở 1001us
            fc.resetPID();              // Xóa sạch I-term góc nghiêng
            altHold.resetController();  // Xóa sạch I-term độ cao
            // Reset cờ takeoff khi Disarm ở cả PosHold lẫn AltHold
            if (activeFlightMode == &modePosHold) {
                modePosHold.updateDisarmedSupervision();
            } else if (activeFlightMode == &modeAltHold) {
                modeAltHold.updateDisarmedSupervision();
            }
        }

        // 7. Đồng bộ góc phục vụ Telemetry gửi lên GCS
        sensorManager.updateEstimations(Roll_kalman, Pitch_kalman, currentYaw, altHold.getEstimatedAltitude());
    }
}

void Task_Telemetry(void *pvParameters) {
    TelemetryPacket pkg = {};
    SystemData sysData = {}; 
    
    // Đếm chu kỳ để gửi dữ liệu GPS ở tần số 10Hz
    uint8_t gpsSendCounter = 0;
    
    while (1) {
        // RÀNG BUỘC AN TOÀN TUYỆT ĐỐI: Chỉ ghi Flash NVS khi Drone ĐÃ DISARM (tránh đơ XIP Cache cả 2 Core trên không!)
        if (pendingPidSave && !isSystemArmed) {
            savePID();
            pendingPidSave = false;
            Serial.println("[NVS] DISARMED: Da tu dong ghi PID moi vao Flash o luong nen an toan!");
        }

        if (pendingParamSave && !isSystemArmed) {
            saveParams();
            pendingParamSave = false;
            Serial.println("[NVS] DISARMED: Da tu dong ghi PARAM moi vao Flash o luong nen!");
        }

        // Lưu nền Single-Blob Mission NVS khi DISARM & gửi MISSION_ACK bền vững sau khi ghi xong
        missionManager.processBackgroundSave(isSystemArmed);

        // ── Full Parameter List: gửi toàn bộ tham số về GCS ──────────────────
        if (pendingParamRequest) {
            pendingParamRequest = false;
            uint8_t total = getParamCount();
            ParamDataPacket pkt = {};
            pkt.msgType = PARAM_DATA;
            for (uint8_t i = 0; i < total; i++) {
                float val;
                if (getParamByIndex(i, pkt.name, &val)) {
                    pkt.value   = val;
                    pkt.is_last = (i == total - 1) ? 1 : 0;
                    espNetwork.sendParamData(pkt);
                    vTaskDelay(pdMS_TO_TICKS(8)); // 8ms gap giữa các gói ESP-NOW
                }
            }
        }

        if (!espNetwork.isLinked()) {
            static uint32_t lastPing = 0;
            if (millis() - lastPing > 1000) {
                lastPing = millis();
                TelemetryPacket pingPkg = {};
                pingPkg.msgType   = PING;
                pingPkg.timestamp = millis();
                espNetwork.sendPingPacket(pingPkg);
            }
        }

        if (sensorManager.readData(sysData)) {
            pkg.msgType = TELEMETRY;
            pkg.roll = sysData.estimatedRoll;  
            pkg.pitch = sysData.estimatedPitch; 
            
            // Chuyển đổi Yaw từ [-180, 180] của thuật toán sang [0, 360] cho giao diện GCS
            pkg.yaw = sysData.estimatedYaw < 0.0f ? sysData.estimatedYaw + 360.0f : sysData.estimatedYaw;              
            
            pkg.alt = sysData.estimatedAltitude; 
            pkg.rawAlt = sysData.altitudeBaro - altHold.getBaroBias();
            
            if (state.flightMode == ALTITUDE_HOLD_MODE && modeAltHold.getIsAltLocked()) {
                pkg.targetAlt = modeAltHold.getTargetAltitude();
            } else if (state.flightMode == POSITION_HOLD_MODE && modePosHold.getIsAltLocked()) {
                pkg.targetAlt = modePosHold.getTargetAltitude();
            } else if (state.flightMode == AUTO_MISSION_MODE) {
                pkg.targetAlt = modeAutoMission.getTargetAlt();
            } else {
                pkg.targetAlt = 0.0f;
            }
            
            pkg.timestamp = millis();
            pkg.armed = isSystemArmed ? 1 : 0;
            pkg.flightMode = (uint8_t)state.flightMode;
            
            // Đọc và nạp các dải xung PWM tay cầm vào Telemetry để vẽ dải xung trên GCS
            RCData rcData;
            if (rc.readRCData(rcData)) {
                pkg.rcRoll     = rcData.rollPWM;
                pkg.rcPitch    = rcData.pitchPWM;
                pkg.rcThrottle = (uint16_t)rcData.throttle;
                pkg.rcYaw      = rcData.yawPWM;
                pkg.rcArm      = (uint16_t)rcData.arm;
                pkg.rcCh6      = rcData.ch6PWM;
                pkg.rcMode     = (uint16_t)rcData.mode;
            } else {
                pkg.rcRoll     = 1500;
                pkg.rcPitch    = 1500;
                pkg.rcThrottle = 1000;
                pkg.rcYaw      = 1500;
                pkg.rcArm      = 1000;
                pkg.rcCh6      = 1500;
                pkg.rcMode     = 1000;
            }
            
            // Phân tách chu kỳ phát ESP-NOW tránh xung đột Wi-Fi TX buffer:
            // Chu kỳ 1-4 (40Hz): Gửi TelemetryPacket
            // Chu kỳ 5   (10Hz): Gửi GpsPacket
            gpsSendCounter++;
            if (gpsSendCounter >= 5) {
                gpsSendCounter = 0;
                
                GpsPacket gpsPkg;
                gpsPkg.msgType = GPS_DATA;
                gpsPkg.lat = sysData.latitude;
                gpsPkg.lon = sysData.longitude;
                gpsPkg.alt = sysData.gpsAltitude;
                // Vận tốc 2D mặt phẳng ngang
                gpsPkg.speed = sqrtf(sysData.gpsVelocityN * sysData.gpsVelocityN + 
                                     sysData.gpsVelocityE * sysData.gpsVelocityE);
                gpsPkg.hdop = sysData.gpsDOP;
                gpsPkg.hAcc = sysData.gpsHAcc;
                // Vận tốc thành phần Bắc/Đông từ Kalman 2D (dùng kiểm tra dấu PosHold trên GCS)
                gpsPkg.velN = kalman2D_PosX.getVelocity();
                gpsPkg.velE = kalman2D_PosY.getVelocity();

                // Tính độ lệch giữa vị trí GPS thô và vị trí Kalman 2D đã lọc (Hiển thị mượt trên GCS)
                if (posHold.isHomeSet()) {
                    float gpsN = 0.0f, gpsE = 0.0f;
                    posHold.getLocalPosition(sysData.latitude, sysData.longitude, gpsN, gpsE);

                    float kalmanN = sysData.estimatedKalmanN;
                    float kalmanE = sysData.estimatedKalmanE;

                    float errN = gpsN - kalmanN;
                    float errE = gpsE - kalmanE;
                    gpsPkg.posError2D = sqrtf(errN * errN + errE * errE);

                    double kLat = 0.0, kLon = 0.0;
                    posHold.getLatLonFromLocal(kalmanN, kalmanE, kLat, kLon);
                    gpsPkg.kalmanLat = kLat;
                    gpsPkg.kalmanLon = kLon;
                } else {
                    gpsPkg.posError2D = 0.0f;
                    gpsPkg.kalmanLat = sysData.latitude;
                    gpsPkg.kalmanLon = sysData.longitude;
                }

                gpsPkg.numSV = sysData.gpsNumSV;
                gpsPkg.gpsFix = sysData.gpsFixMode;
                gpsPkg.timestamp = sysData.gpsTimestamp;
                
                espNetwork.sendGpsPacket(gpsPkg);
            } else {
                espNetwork.sendTelemetry(pkg);
                if (isImuStreaming) {
                    ImuRawPacket imuPkg;
                    imuPkg.msgType = IMU_RAW_DATA;
                    imuPkg.ax = sysData.accelX;
                    imuPkg.ay = sysData.accelY;
                    imuPkg.az = sysData.accelZ;
                    imuPkg.gx = sysData.gyroX;
                    imuPkg.gy = sysData.gyroY;
                    imuPkg.gz = sysData.gyroZ;
                    imuPkg.timestamp = millis();
                    espNetwork.sendImuRawPacket(imuPkg);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void Task_ReadGPS(void *pvParameters) {
    // Khởi tạo Serial2 (2048B RX buffer) và tự động ép khóa UBX-NAV-PVT 10Hz
    gps.begin(Serial2, GPS_BAUDRATE, GPS_RX_PIN, GPS_TX_PIN);

    bool     ubxAnnounced  = false;
    bool     warnAnnounced = false;
    uint8_t  retryCount    = 0;
    uint32_t lastRetryMs   = millis();

    if (gps.isUbxLocked()) {
        ubxAnnounced = true;
        DEBUG_PRINTLN("[GPS] Khoa thanh cong UBX-NAV-PVT 10Hz (Sats > 12, Doppler ON)!");
        espNetwork.sendGCSMessage(0, "GPS UBX 10Hz: OK (Doppler ON)");
    } else {
        DEBUG_PRINTLN("[GPS] Chua khoa duoc UBX luc khoi dong -> se tu dong thu lai khi DISARM...");
        espNetwork.sendGCSMessage(1, "GPS: Dang tu dong khoa UBX 10Hz...");
    }

    while (1) {
        if (gps.read()) {
            sensorManager.updateGPS(
                gps.getLatitude(),
                gps.getLongitude(),
                gps.getAltitudeMSL(),
                gps.getVelN(),
                gps.getVelE(),
                gps.getVelD(),
                gps.getNumSV(),
                gps.getFixType(),
                gps.getHAcc(),
                gps.getHDOP(),
                millis(),
                gps.isUbxLocked()
            );
        }

        // Báo ngay lên GCS 1 lần ngay khoảnh khắc GPS khóa thành công UBX-NAV-PVT
        if (gps.isUbxLocked() && !ubxAnnounced) {
            ubxAnnounced  = true;
            warnAnnounced = false;
            DEBUG_PRINTLN("[GPS] Da khoa UBX-NAV-PVT 10Hz thanh cong!");
            espNetwork.sendGCSMessage(0, "GPS UBX 10Hz: OK (Doppler ON)");
        }

        // Tự hồi phục an toàn: CHỈ gửi lại lệnh cấu hình khi ĐANG DISARM (dưới đất)
        // nếu vẫn chưa nhận được gói UBX nhị phân (tối đa 5 lần, mỗi lần cách nhau 3 giây)
        uint32_t now = millis();
        if (!gps.isUbxLocked() && !isSystemArmed && (now - lastRetryMs >= 3000)) {
            lastRetryMs = now;
            if (retryCount < 5) {
                retryCount++;
                DEBUG_PRINTF("[GPS] Thu gui lai cau hinh UBX 10Hz lan %u/5...\n", retryCount);
                gps.retryUbxConfig();
            } else if (!warnAnnounced) {
                warnAnnounced = true;
                if (gps.hasSeenNmea()) {
                    DEBUG_PRINTLN("[GPS] LOI: Chi doc duoc NMEA 12 sats! Kiem tra day TX GPIO 13 -> GPS RX!");
                    espNetwork.sendGCSMessage(2, "LOI GPS: Chi thay NMEA 12 sats! Kiem tra day GPIO 13 -> GPS RX!");
                } else {
                    DEBUG_PRINTLN("[GPS] LOI: Khong nhan duoc du lieu GPS tren GPIO 12!");
                    espNetwork.sendGCSMessage(2, "LOI GPS: Mat tin hieu UART2 (GPIO 12/13)!");
                }
            }
        }

        // Đọc UART GPS ở 200Hz (5ms/lần) để xả ngay lập tức gói nhị phân UBX-NAV-PVT 100B ở nhịp 10Hz
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void Task_ReadMT06(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(10); // 100Hz loop

    while (1) {
        rangeMT06.update();
        sensorManager.updateLidar(rangeMT06.getDistance(),
                                  rangeMT06.isValid(),
                                  rangeMT06.getLastPacketMs());
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}