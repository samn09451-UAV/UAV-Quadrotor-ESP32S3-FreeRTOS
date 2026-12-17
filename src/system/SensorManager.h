#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include <Arduino.h>

extern SemaphoreHandle_t gpsSemaphore;
extern SemaphoreHandle_t optFlowSemaphore;

struct SystemData {
    // Dữ liệu IMU 6 trục (Đã dọn sạch accelRoll, accelPitch thừa)
    float accelX, accelY, accelZ;
    float gyroX, gyroY, gyroZ;
    uint32_t imuTimestamp;

    float altitudeBaro;
    uint32_t baroTimestamp;

    double latitude, longitude;
    float gpsAltitude;
    float gpsVelocityN, gpsVelocityE, gpsVelocityD;
    uint32_t gpsTimestamp;

    uint8_t gpsNumSV;      
    uint8_t gpsFixMode;    
    float gpsHAcc;         
    float gpsDOP;
    bool  gpsVelValid;     // true khi có vận tốc Doppler thật từ gói UBX-NAV-PVT (không phải NMEA fallback)

    float flowVelocityX, flowVelocityY;
    uint32_t flowTimestamp;
    bool  flowValid;
    uint8_t flowQuality;

    float lidarAltitude;
    bool  lidarValid;
    uint32_t lidarTimestamp;

    float magX, magY, magZ;
    bool  magValid;
    uint32_t magTimestamp;
    
    float estimatedRoll;
    float estimatedPitch;
    float estimatedYaw;
    float estimatedAltitude;
    float estimatedKalmanN;
    float estimatedKalmanE;
};

class SensorManager {
private:
    SystemData _data;
    portMUX_TYPE _spinlock; // Spinlock siêu nhanh (< 2us), triệt tiêu 100% Priority Inversion xuyên nhân

public:
    SensorManager();
    void init();

    // Rút gọn chỉ nhận 6 trục IMU + timestamp
    void updateIMU(float ax, float ay, float az, float gx, float gy, float gz, uint32_t timestamp);
    
    void updateGPS(double lat, double lon, float alt, float vn, float ve, float vd, 
                   uint8_t numSV, uint8_t fixMode, float hAcc, float dop, uint32_t timestamp,
                   bool velValid = true);
    void updateBaro(float alt, uint32_t timestamp);
    void updateLidar(float dist_m, bool valid, uint32_t timestamp);
    void updateOptFlow(float vx, float vy, uint32_t timestamp);
    void updateOptFlow(float vx, float vy, bool flowValid, uint8_t quality,
                       float altitude, bool rangeValid, uint32_t timestamp);
    void updateCompass(float mag_x, float mag_y, float mag_z, uint32_t timestamp, bool valid = true);
    
    void updateEstimations(float roll, float pitch, float yaw, float alt);
    void updateKalmanPosition(float kalmanN, float kalmanE);
    
    bool readAllData(SystemData &outputData);
    bool readData(SystemData &outputData); 
};

extern SensorManager sensorManager;

#endif