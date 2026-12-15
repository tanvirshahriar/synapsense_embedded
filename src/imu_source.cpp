#include <Arduino.h>
#include <math.h>
#include <Wire.h>
#include "LSM6DS3.h"
#include "imu_source.h"
#include "config.h"

// ---------------- Real IMU: LSM6DS3TR-C on the XIAO Sense ----------------
// I2C address 0x6A. Readings come out in g (accel) and deg/s (gyro).
static LSM6DS3 imu(I2C_MODE, 0x6A);

static bool realBegin() {
#ifdef PIN_LSM6DS3TR_C_POWER
  // The Sense board powers the IMU from a GPIO pin; turn it on first
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(10);
#endif
  imu.settings.accelRange      = 16;    // +-16 g, so seizure jerks do not clip
  imu.settings.accelSampleRate = 104;   // Hz, internal rate (we read at 50 Hz)
  imu.settings.gyroRange       = 2000;  // +-2000 deg/s
  imu.settings.gyroSampleRate  = 104;
  if (imu.begin() != 0) return false;   // 0 = OK
  return true;
}

static bool realRead(Sample& s) {
  s.ax = imu.readFloatAccelX(); s.ay = imu.readFloatAccelY(); s.az = imu.readFloatAccelZ();
  s.gx = imu.readFloatGyroX();  s.gy = imu.readFloatGyroY();  s.gz = imu.readFloatGyroZ();
  // A worn or resting sensor always feels ~1 g of gravity.
  // All-zero accel means the read failed (bus error or sensor unpowered).
  if (s.ax == 0 && s.ay == 0 && s.az == 0) return false;
  if (isnan(s.ax) || isnan(s.gx)) return false;
  return true;
}

// ---------------- Public functions ----------------
bool imuBegin() {
  return realBegin();
}

bool imuRead(Sample& s) {
  s.t_ms = millis();
  return realRead(s);
}
