#pragma once
#include <stdint.h>
#include "config.h"
#include "ring_buffer.h"

// Two-stage seizure detector.
// Stage 1: is this 4 s window strong, rotational and rhythmic at 3-8 Hz?
// Stage 2: has that pattern lasted long enough (persistence score)?
// No Arduino code in here, so it also runs on a laptop for testing.

enum class DetState { Normal, Candidate, Alert, Fault };

struct Features {
  float accRms;     // g, movement strength with gravity removed
  float gyroRms;    // deg/s, rotation strength
  float freqHz;     // dominant rhythm, 0 if none found in 3-8 Hz
  float rhythm;     // 0..1, autocorrelation peak (1 = perfectly periodic)
  bool  saturated;  // a reading hit the sensor limit
  bool  stuck;      // readings frozen (sensor fault)
};

struct DetResult {
  DetState state;
  Features f;
  bool    candidate;   // this window passed stage 1
  int     score;       // stage 2 persistence score
  uint8_t confidence;  // 0..100, for the alert message
  bool    newAlert;    // true only on the window that raised the alert
};

void      detectorReset();
Features  computeFeatures(const SampleBuffer<BUFFER_SIZE>& buf);
DetResult detectorStep(const SampleBuffer<BUFFER_SIZE>& buf, uint32_t nowMs);
