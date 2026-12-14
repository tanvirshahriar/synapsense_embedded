// SynapSense - wrist seizure detection prototype
// Sampling (timer) -> 5 s data window -> 2-stage detector -> LED + Bluetooth alert

#include <Arduino.h>
#include <mbed.h>
#include "config.h"
#include "ring_buffer.h"
#include "imu_source.h"
#include "led_status.h"
#include "ble_link.h"
#include "detector.h"
#include "battery.h"

// ---- Timer ----
// The hardware timer only raises a counter. The I2C read happens in loop(),
// because I2C must not run inside an interrupt.
static mbed::Ticker sampleTicker;
static volatile uint32_t ticksPending = 0;
static void onSampleTick() { ticksPending++; }

// ---- Data window (last 5 s on the board) ----
static SampleBuffer<BUFFER_SIZE> window;

// ---- Health ----
static bool     imuOk         = false;
static bool     bleOk         = false;
static uint32_t samplesTaken  = 0;
static uint32_t missedSamples = 0;   // timer fired again before we caught up
static uint32_t badReads      = 0;
static uint32_t badThisHop    = 0;
static int      samplesSinceHop = 0;

static DetResult last = {};          // latest detector output
static uint32_t lastBleStatus = 0;
static uint32_t lastBattMs    = 0;

// Battery: read it, send the level to the phone, print it
static void updateBattery() {
  int mV = batteryMilliVolts();
  uint8_t pct = mV ? batteryPercent(mV) : 0;
  bool low = mV && mV < VBAT_LOW_MV;
  if (bleOk) bleSetBattery(pct, low);
  if (Serial) {
    Serial.print("battery=");  Serial.print(mV);
    Serial.print("mV ");       Serial.print(pct); Serial.print("%");
    Serial.println(low ? " LOW" : "");
  }
}

static void handleSerialCommands() {
  // r / w / s = fake data: rest, walk, seizure (until the real sensor is in)
  // b = send a test alert over Bluetooth
  while (Serial.available()) {
    switch (Serial.read()) {
      case 'r': imuSetFakeMode(FakeMode::Rest);    break;
      case 'w': imuSetFakeMode(FakeMode::Walk);    break;
      case 's': imuSetFakeMode(FakeMode::Seizure); break;
      case 'b': bleSendAlert(99, millis());        break;
    }
  }
}

static const char* stateName(DetState s) {
  switch (s) {
    case DetState::Candidate: return "CHECK";
    case DetState::Alert:     return "ALERT";
    case DetState::Fault:     return "FAULT";
    default:                  return "OK";
  }
}

// One line per window: these are the numbers to tune thresholds with
static void printWindow(const DetResult& r) {
  Serial.print(USE_FAKE_IMU ? imuFakeModeName() : "imu");
  Serial.print(" acc=");    Serial.print(r.f.accRms, 2);
  Serial.print("g gyro=");  Serial.print(r.f.gyroRms, 0);
  Serial.print(" f=");      Serial.print(r.f.freqHz, 1);
  Serial.print("Hz rhythm="); Serial.print(r.f.rhythm, 2);
  Serial.print(r.candidate ? " C" : "  ");
  Serial.print(" score=");  Serial.print(r.score);
  Serial.print(" ");        Serial.print(stateName(r.state));
  Serial.print(" missed="); Serial.print(missedSamples);
  Serial.print(" bad=");    Serial.println(badReads);
}

static void runDetector() {
  last = detectorStep(window, millis());

  // Device faults are reported separately from seizure alerts
  bool fault = !imuOk || last.state == DetState::Fault ||
               badThisHop > HOP_SAMPLES / 10;          // >10% bad reads this second
  badThisHop = 0;
  if (fault) last.state = DetState::Fault;

  switch (last.state) {
    case DetState::Normal:    ledSet(LedState::Normal);    break;
    case DetState::Candidate: ledSet(LedState::Candidate); break;
    case DetState::Alert:     ledSet(LedState::Alert);     break;
    case DetState::Fault:     ledSet(LedState::Fault);     break;
  }

  if (last.newAlert && bleOk) bleSendAlert(last.confidence, millis());
  if (Serial) printWindow(last);
}

void setup() {
  Serial.begin(115200);
  ledBegin();

  imuOk = imuBegin();
  if (!imuOk) Serial.println("IMU not found");

  bleOk = bleBegin();
  if (!bleOk) Serial.println("BLE failed to start");

  batteryBegin();
  updateBattery();   // first reading right away, then once a minute

  if (!imuOk || !bleOk) ledSet(LedState::Fault);   // keep running so the fault is visible

  sampleTicker.attach(&onSampleTick, std::chrono::milliseconds(SAMPLE_PERIOD_MS));
}

void loop() {
  // 1. Take any samples the timer asked for
  uint32_t pending;
  noInterrupts(); pending = ticksPending; ticksPending = 0; interrupts();

  if (pending > 0) {
    if (pending > 1) missedSamples += pending - 1;   // we fell behind
    Sample s;
    if (imuOk && imuRead(s)) {
      window.push(s);
      samplesTaken++;
    } else {
      badReads++; badThisHop++;
    }

    // 2. Every 1 s, once 4 s of data exist, run the detector
    if (++samplesSinceHop >= HOP_SAMPLES && window.size() >= ANALYSIS_SAMPLES) {
      samplesSinceHop = 0;
      runDetector();
    }
  }

  // 3. Keep Bluetooth, the LED and serial responsive
  if (bleOk) bleUpdate();
  ledUpdate();
  handleSerialCommands();

  // 4. Battery level once a minute
  if (millis() - lastBattMs >= BATT_PERIOD_MS) {
    lastBattMs = millis();
    updateBattery();
  }

  // 5. Status to the phone every 10 s, e.g. "OK s=0 miss=0"
  if (bleOk && millis() - lastBleStatus >= BLE_STATUS_MS) {
    lastBleStatus = millis();
    char st[21];
    snprintf(st, sizeof(st), "%s s=%d miss=%lu", stateName(last.state),
             last.score, (unsigned long)(missedSamples % 100000));
    bleSendStatus(st);
  }
}
