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

// ---------------- Fake IMU (kept for testing without the sensor) ----------------
static FakeMode mode = FakeMode::Rest;

void imuSetFakeMode(FakeMode m) { mode = m; }

const char* imuFakeModeName() {
  switch (mode) {
    case FakeMode::Walk:    return "walk";
    case FakeMode::Seizure: return "seizure";
    default:                return "rest";
  }
}

static float noise(float amp) { return amp * ((random(-1000, 1000)) / 1000.0f); }

static void fakeSample(Sample& s) {
  float t = millis() / 1000.0f;
  s.ax = 0; s.ay = 0; s.az = 1.0f;
  s.gx = 0; s.gy = 0; s.gz = 0;
  switch (mode) {
    case FakeMode::Rest:
      s.ax += noise(0.02f); s.ay += noise(0.02f); s.az += noise(0.02f);
      s.gx += noise(2);     s.gy += noise(2);     s.gz += noise(2);
      break;
    case FakeMode::Walk:
      s.ax += 0.3f * sinf(2 * PI * 2.0f * t) + noise(0.05f);
      s.ay += 0.2f * sinf(2 * PI * 2.0f * t + 1) + noise(0.05f);
      s.gx += 60 * sinf(2 * PI * 2.0f * t) + noise(5);
      break;
    case FakeMode::Seizure:
      s.ax += 1.5f * sinf(2 * PI * 4.0f * t) + noise(0.3f);
      s.ay += 1.2f * sinf(2 * PI * 4.0f * t + 0.5f) + noise(0.3f);
      s.az += 0.8f * sinf(2 * PI * 4.0f * t + 1) + noise(0.3f);
      s.gx += 300 * sinf(2 * PI * 4.0f * t) + noise(30);
      s.gy += 250 * sinf(2 * PI * 4.0f * t + 1) + noise(30);
      break;
  }
}

// ---------------- Public functions ----------------
bool imuBegin() {
  if (USE_FAKE_IMU) return true;
  return realBegin();
}

bool imuRead(Sample& s) {
  s.t_ms = millis();
  if (USE_FAKE_IMU) { fakeSample(s); return true; }
  return realRead(s);
}
