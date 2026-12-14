#pragma once
#include <stdint.h>

// Battery level of the LiPo on the XIAO's BAT+/BAT- pads.
// The board has a divider: P0.31 sees VBAT * 510k / (1M + 510k).

void    batteryBegin();
int     batteryMilliVolts();      // 0 if no battery is attached
uint8_t batteryPercent(int mV);   // 0..100, rough estimate
