#ifndef FLIGHT_TASKS_H
#define FLIGHT_TASKS_H

#include <Arduino.h>
#include <Preferences.h>

#include "../sensors/ICM20602.h"       
#include "../sensors/Baro_BMP388.h"
#include "../sensors/GPS_UBLOX.h"
#include "../sensors/Range_MT06.h"
#include "../control/Controller.h"
#include "../control/alt_hold.h"
#include "../control/modes/FlightMode.h"
#include "../control/modes/ModeStabilize.h"
#include "../control/modes/ModeAltHold.h"
#include "../control/modes/ModePosHold.h"
#include "../mission/ModeAutoMission.h"
#include "../mission/MissionManager.h"
#include "../estimation/AttitudeEstimator.h"
#include "../estimation/ESEKF_Attitude.h"
#include "../estimation/Kalman2D_Altitude.h"
#include "../estimation/Kalman2D_Position.h"
#include "../sensors/QMC5883P.h" 
#include "../drivers/RC_Receiver.h"
#include "../drivers/EspNowManager.h"
#if __has_include("SensorManager.h")
#include "SensorManager.h"
#elif __has_include("../../system/SensorManager.h")
#include "../../system/SensorManager.h"
#elif __has_include("../system/SensorManager.h")
#include "../system/SensorManager.h"
#elif __has_include("src/system/SensorManager.h")
#include "src/system/SensorManager.h"
#endif

// Chế độ bay của Drone (Giữ nguyên enum để tương thích cấu trúc hiện tại)
enum FlightModeType { STABILIZE_MODE = 0, ALTITUDE_HOLD_MODE = 1, POSITION_HOLD_MODE = 2, AUTO_MISSION_MODE = 3 };

// Struct quản lý toàn bộ trạng thái hệ thống tập trung
struct SystemState {
    bool isArmed;                   // Cờ trạng thái Arm/Disarm động cơ
    FlightModeType flightMode;      // Chế độ bay hiện tại (dùng enum để tương thích)
    float currentYaw;               // Góc hướng mũi tích lũy (-180 đến 180 độ)
    bool requestRecalib;            // Yêu cầu hiệu chuẩn lại độ cao
};

// Khai báo đối tượng bên ngoài
extern ICM20602 imu;                   
extern Baro_BMP388 baro;
extern Preferences prefs;
// [ESEKF] Bộ ước lượng tư thế mới 9 trạng thái (thay thế AttitudeEstimator)
extern ESEKF_Attitude ekf;
// extern AttitudeEstimator attitudeEstimator; // Đã thay bằng ESEKF_Attitude ekf
// [ĐÃ XÓA extern kalmanZ - dùng trực tiếp qua extern AltHold altHold]
extern Kalman2D_Position kalman2D_PosX;
extern Kalman2D_Position kalman2D_PosY;
extern FlightController fc;
extern QMC5883P compass; 

// Khai báo quản lý chế độ bay 
extern FlightMode* activeFlightMode;
void switchFlightMode(FlightMode* newMode);

// Khai báo các biến toàn cục hệ thống
extern SystemState state;
extern volatile bool isSystemArmed;
extern volatile bool requireArmSwitchLow; // Bắt buộc gạt công tắc ARM về OFF trước khi mở khóa lại sau Failsafe/Auto-Disarm
extern float currentYaw;
extern bool request_recalib;
extern volatile bool pendingPidSave;
extern volatile bool pendingGcsCalibAccel;
extern volatile bool pendingGcsCalibRc;
extern volatile bool pendingGcsCalibCompass;
extern TaskHandle_t taskImuHandle;
extern TaskHandle_t taskI2cHandle;
extern TaskHandle_t taskRcHandle;
extern TaskHandle_t taskFcHandle;
extern TaskHandle_t taskMt06Handle;

// Các hàm phân rã logic điều khiển
void readInputs(RCData &rcData, SystemData &sysData);
void processSafetyAndArming(const RCData &rcData, const SystemData &sysData);
void estimateAttitudeAndAltitude(const SystemData &sysData, float dt, float &roll_out, float &pitch_out);
void writeEscOutputs(const FlightController &fc, bool armed);

// Khai báo các Task FreeRTOS chính
void handleSerialCommands();
void Task_ReadIMU(void *pvParameters);
void Task_ReadRC(void *pvParameters);
void Task_FlightControl(void *pvParameters);
void Task_Telemetry(void *pvParameters);
void Task_ReadGPS(void *pvParameters);
void Task_ReadI2C_Sensors(void *pvParameters);
void Task_ReadMT06(void *pvParameters);

#endif