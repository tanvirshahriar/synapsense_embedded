#pragma once
#include <stdint.h>

// Bluetooth link to the phone (read with nRF Connect, no custom app).
//
// Service  "SynapSense"   62ef0000-1746-404d-a7c3-e6d902a31e5e
//   Alert  (read+notify)  62ef0001-...  text, sent once per suspected event
//   Status (read+notify)  62ef0002-...  text, sent every 10 s and on changes
//   Battery (read+notify) 62ef0003-...  text, e.g. "BATTERY 80%", once a minute
// Standard Battery Service 0x180F
//   Battery Level (read+notify) 0x2A19  one byte, 0..100 %

bool bleBegin();                                    // false if the radio fails to start
void bleUpdate();                                   // call every loop(); never blocks
bool bleConnected();
void bleSendAlert(uint8_t confidencePct, uint32_t eventTimeMs);
void bleSendStatus(const char* text);
void bleSetBattery(uint8_t percent, bool low);
