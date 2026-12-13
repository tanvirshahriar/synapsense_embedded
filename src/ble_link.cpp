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

static bool wasConnected = false;

bool bleBegin() {
  if (!BLE.begin()) return false;

  BLE.setLocalName("SynapSense");
  BLE.setDeviceName("SynapSense");
  BLE.setAdvertisedService(synapService);

  synapService.addCharacteristic(alertChar);
  synapService.addCharacteristic(statusChar);
  BLE.addService(synapService);

  alertChar.writeValue("NO EVENT");
  statusChar.writeValue("STARTING");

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
