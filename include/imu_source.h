#pragma once
#include "ring_buffer.h"

// Where samples come from. Fake data now, the real LSM6DS3 on Saturday.
enum class FakeMode { Rest, Walk, Seizure };

bool imuBegin();                  // returns false if the sensor is not found
bool imuRead(Sample& out);        // returns false on a bad read
void imuSetFakeMode(FakeMode m);  // only used by the fake source
const char* imuFakeModeName();
