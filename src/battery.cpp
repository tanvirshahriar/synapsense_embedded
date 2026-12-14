#include <Arduino.h>
#include <mbed.h>
#include "battery.h"
#include "config.h"

// P0.14 must stay LOW to connect the divider.
// (Seeed warns that driving it HIGH while charging can damage the pin.)
static mbed::DigitalOut vbatEnable(P0_14, 0);
static mbed::AnalogIn   vbatAdc(P0_31);

void batteryBegin() {
  vbatEnable = 0;
}

int batteryMilliVolts() {
  // Average 8 readings to smooth out ADC noise
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += vbatAdc.read_u16();
  float frac = (sum / 8.0f) / 65535.0f;                     // 0..1 of ADC range
  int mV = (int)(frac * ADC_FULL_SCALE_MV * VBAT_DIVIDER);
  return mV >= VBAT_PLAUSIBLE_MV ? mV : 0;                  // too low = no battery
}

// LiPo voltage is not linear with charge, so use a small lookup table
uint8_t batteryPercent(int mV) {
  static const int     volts[] = {3300, 3500, 3650, 3750, 3850, 3950, 4050, 4200};
  static const uint8_t pct[]   = {   0,    5,   15,   35,   55,   70,   85,  100};
  if (mV <= volts[0]) return 0;
  for (int i = 1; i < 8; i++) {
    if (mV <= volts[i])
      return pct[i - 1] + (pct[i] - pct[i - 1]) * (mV - volts[i - 1]) / (volts[i] - volts[i - 1]);
  }
  return 100;
}
