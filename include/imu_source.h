#pragma once
#include "ring_buffer.h"

// Reads the on-board LSM6DS3TR-C IMU (accel in g, gyro in deg/s).

bool imuBegin();              // returns false if the sensor is not found
bool imuRead(Sample& out);    // returns false on a bad read
