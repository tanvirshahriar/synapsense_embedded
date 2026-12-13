#pragma once

// What the on-board RGB LED shows
enum class LedState {
  Normal,     // short green blink every 3 s  (monitoring)
  Candidate,  // blue blink, 2 Hz             (possible event, checking)
  Alert,      // red fast blink, 5 Hz         (suspected seizure)
  Fault       // purple slow blink, 1 Hz      (sensor or data problem)
};

void ledBegin();
void ledSet(LedState s);
LedState ledGet();
void ledUpdate();   // call often from loop(); never blocks
