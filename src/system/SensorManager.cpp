#include "SensorManager.h"

SemaphoreHandle_t gpsSemaphore = NULL;
SemaphoreHandle_t optFlowSemaphore = NULL;
SensorManager sensorManager; 

SensorManager::SensorManager() : _spinlock(portMUX_INITIALIZER_UNLOCKED) {
    memset(&_data, 0, sizeof(SystemData));
}

void SensorManager::init() {
    gpsSemaphore = xSemaphoreCreateBinary();
    optFlowSemaphore = xSemaphoreCreateBinary();

    taskENTER_CRITICAL(&_spinlock);
    memset(&_data, 0, sizeof(SystemData));
    taskEXIT_CRITICAL(&_spinlock);
    
    Serial.println("[SENSOR MANAGER] Khoi tao Spinlock da nhan (< 2us, Zero Priority Inversion) thanh cong.");
}

void SensorManager::updateIMU(float ax, float ay, float az, float gx, float gy, float gz, uint32_t timestamp) {
    taskENTER_CRITICAL(&_spinlock);
    _data.accelX = ax;
    _data.accelY = ay;
    _data.accelZ = az;
    _data.gyroX  = gx;
    _data.gyroY  = gy;
    _data.gyroZ  = gz;
    _data.imuTimestamp = timestamp;
    taskEXIT_CRITICAL(&_spinlock);
}

void SensorManager::updateGPS(double lat, double lon, float alt, float vn, float ve, float vd, 
                               uint8_t numSV, uint8_t fixMode, float hAcc, float dop, uint32_t timestamp,
                               bool velValid) {
    taskENTER_CRITICAL(&_spinlock);
    _data.latitude = lat; _data.longitude = lon; _data.gpsAltitude = alt;
    _data.gpsVelocityN = vn; _data.gpsVelocityE = ve; _data.gpsVelocityD = vd;
    _data.gpsNumSV = numSV; _data.gpsFixMode = fixMode;
    _data.gpsHAcc = hAcc; _data.gpsDOP = dop;
    _data.gpsVelValid = velValid;
    _data.gpsTimestamp = timestamp;
    taskEXIT_CRITICAL(&_spinlock);
}

void SensorManager::updateBaro(float alt, uint32_t timestamp) {
    taskENTER_CRITICAL(&_spinlock);
    _data.altitudeBaro = alt;
    _data.baroTimestamp = timestamp;
    taskEXIT_CRITICAL(&_spinlock);
}

void SensorManager::updateLidar(float dist_m, bool valid, uint32_t timestamp) {
    taskENTER_CRITICAL(&_spinlock);
    _data.lidarAltitude  = dist_m;
    _data.lidarValid     = valid;
    _data.lidarTimestamp = timestamp;
    taskEXIT_CRITICAL(&_spinlock);
}

void SensorManager::updateOptFlow(float vx, float vy, uint32_t timestamp) {
    taskENTER_CRITICAL(&_spinlock);
    _data.flowVelocityX = vx; 
    _data.flowVelocityY = vy;
    _data.flowTimestamp = timestamp;
    taskEXIT_CRITICAL(&_spinlock);
    if (optFlowSemaphore) xSemaphoreGive(optFlowSemaphore);
}

void SensorManager::updateOptFlow(float vx, float vy, bool flowValid, uint8_t quality,
                                   float altitude, bool rangeValid, uint32_t timestamp) {
    taskENTER_CRITICAL(&_spinlock);
    _data.flowVelocityX = vx; 
    _data.flowVelocityY = vy;
    _data.flowValid     = flowValid;
    _data.flowQuality   = quality;
    _data.lidarAltitude = altitude;
    _data.lidarValid    = rangeValid;
    _data.flowTimestamp = timestamp;
    taskEXIT_CRITICAL(&_spinlock);
    if (optFlowSemaphore) xSemaphoreGive(optFlowSemaphore);
}

void SensorManager::updateEstimations(float roll, float pitch, float yaw, float alt) {
    taskENTER_CRITICAL(&_spinlock);
    _data.estimatedRoll = roll;
    _data.estimatedPitch = pitch;
    _data.estimatedYaw = yaw;
    _data.estimatedAltitude = alt;
    taskEXIT_CRITICAL(&_spinlock);
}

void SensorManager::updateKalmanPosition(float kalmanN, float kalmanE) {
    taskENTER_CRITICAL(&_spinlock);
    _data.estimatedKalmanN = kalmanN;
    _data.estimatedKalmanE = kalmanE;
    taskEXIT_CRITICAL(&_spinlock);
}

bool SensorManager::readAllData(SystemData &outputData) {
    taskENTER_CRITICAL(&_spinlock);
    outputData = _data;
    taskEXIT_CRITICAL(&_spinlock);
    return true;
}

bool SensorManager::readData(SystemData &outputData) {
    return readAllData(outputData);
}

void SensorManager::updateCompass(float mag_x, float mag_y, float mag_z, uint32_t timestamp, bool valid) {
    taskENTER_CRITICAL(&_spinlock);
    _data.magX = mag_x;
    _data.magY = mag_y;
    _data.magZ = mag_z;
    _data.magValid = valid;
    _data.magTimestamp = timestamp;
    taskEXIT_CRITICAL(&_spinlock);
}