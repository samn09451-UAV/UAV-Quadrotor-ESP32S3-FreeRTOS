#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "../config/DebugUtils.h"
#include "../sensors/ICM20602.h" // GIỮ NGUYÊN ICM20602
#include "../sensors/QMC5883P.h" // Nạp la bàn
#include <Arduino.h>
#include <Preferences.h>

class Calibration {
public:
  static void begin(ICM20602 &imu, Preferences &prefs);
  static void loadAccelBias(ICM20602 &imu, Preferences &prefs);
  static void runAccelCalib(ICM20602 &imu, Preferences &prefs);
  static void loadGyroBias(ICM20602 &imu, Preferences &prefs);
  static void runGyroCalib(ICM20602 &imu, Preferences &prefs);
  static void runCompassCalib(QMC5883P &compass,
                              Preferences &prefs);  // Chạy hiệu chuẩn la bàn (Sphere Fit)
  static void loadCompassCalib(QMC5883P &compass,
                               Preferences &prefs); // Nạp calib la bàn từ Flash khi boot
};

#endif