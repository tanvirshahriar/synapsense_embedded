#include <Arduino.h>
#include <ArduinoBLE.h>
#include "ble_link.h"

// Text values are kept under 20 bytes so they fit in one BLE packet.
static const int MAX_LEN = 20;

static BLEService synapService("62ef0000-1746-404d-a7c3-e6d902a31e5e");
static BLEStringCharacteristic alertChar ("62ef0001-1746-404d-a7c3-e6d902a31e5e",
                                          BLERead | BLENotify, MAX_LEN);
static BLEStringCharacteristic statusChar("62ef0002-1746-404d-a7c3-e6d902a31e5e",
                                          BLERead | BLENotify, MAX_LEN);
static BLEStringCharacteristic battText  ("62ef0003-1746-404d-a7c3-e6d902a31e5e",
                                          BLERead | BLENotify, MAX_LEN);

// Standard Battery Service: nRF Connect shows it as "Battery Level" in %
static BLEService battService("180F");
static BLEUnsignedCharCharacteristic battLevelChar("2A19", BLERead | BLENotify);

static bool wasConnected = false;

bool bleBegin() {
  if (!BLE.begin()) return false;

  BLE.setLocalName("SynapSense");
  BLE.setDeviceName("SynapSense");
  BLE.setAdvertisedService(synapService);

  synapService.addCharacteristic(alertChar);
  synapService.addCharacteristic(statusChar);
  synapService.addCharacteristic(battText);
  BLE.addService(synapService);

  battService.addCharacteristic(battLevelChar);
  BLE.addService(battService);

  alertChar.writeValue("NO EVENT");
  statusChar.writeValue("STARTING");
  battText.writeValue("BATTERY --");
  battLevelChar.writeValue(0);

  BLE.advertise();
  return true;
}

void bleUpdate() {
  BLE.poll();   // handles connect/disconnect and requests from the phone

  bool now = BLE.connected();
  if (now != wasConnected) {
    wasConnected = now;
    Serial.println(now ? "BLE: phone connected" : "BLE: phone disconnected");
    if (!now) BLE.advertise();   // be findable again after a disconnect
  }
}

bool bleConnected() { return BLE.connected(); }

// Example: "SEIZURE c=87 t=1234" (t = seconds since power-on)
void bleSendAlert(uint8_t confidencePct, uint32_t eventTimeMs) {
  char msg[MAX_LEN + 1];
  snprintf(msg, sizeof(msg), "SEIZURE c=%u t=%lu",
           (unsigned)confidencePct, (unsigned long)(eventTimeMs / 1000));
  alertChar.writeValue(msg);     // phone gets a notification if subscribed
  Serial.print("BLE alert sent: "); Serial.println(msg);
}

void bleSendStatus(const char* text) {
  statusChar.writeValue(text);
}

// Battery level two ways: readable text ("BATTERY 80%" or "BATTERY 20% LOW")
// in our service, and the standard 0x2A19 number that phones understand
void bleSetBattery(uint8_t percent, bool low) {
  char msg[MAX_LEN + 1];
  snprintf(msg, sizeof(msg), "BATTERY %u%%%s", (unsigned)percent, low ? " LOW" : "");
  battText.writeValue(msg);
  battLevelChar.writeValue(percent);
}
