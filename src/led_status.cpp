#include <Arduino.h>
#include "led_status.h"

// The XIAO RGB LED is active LOW: LOW = on, HIGH = off.
static LedState state = LedState::Normal;
static uint32_t stateStart = 0;

static void rgb(bool r, bool g, bool b) {
  digitalWrite(LEDR, r ? LOW : HIGH);
  digitalWrite(LEDG, g ? LOW : HIGH);
  digitalWrite(LEDB, b ? LOW : HIGH);
}

void ledBegin() {
  pinMode(LEDR, OUTPUT);
  pinMode(LEDG, OUTPUT);
  pinMode(LEDB, OUTPUT);
  rgb(false, false, false);
}

void ledSet(LedState s) {
  if (s == state) return;
  state = s;
  stateStart = millis();
}

LedState ledGet() { return state; }

// Non-blocking: decides on/off from elapsed time, no delay()
void ledUpdate() {
  uint32_t t = millis() - stateStart;
  switch (state) {
    case LedState::Normal:    rgb(false, (t % 3000) < 50,  false); break;
    case LedState::Candidate: rgb(false, false, (t % 500) < 250);  break;
    case LedState::Alert:     rgb((t % 200) < 100, false, false);  break;
    case LedState::Fault: { bool on = (t % 1000) < 500; rgb(on, false, on); break; }
  }
}
