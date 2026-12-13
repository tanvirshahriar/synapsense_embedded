#pragma once
#include <stdint.h>

// One IMU reading
struct Sample {
  uint32_t t_ms;        // time stamp
  float ax, ay, az;     // acceleration in g
  float gx, gy, gz;     // angular rate in deg/s
};

// Fixed-size circular buffer: always holds the most recent N samples.
// No dynamic memory, so it is safe on a microcontroller.
template <int N>
class SampleBuffer {
 public:
  void push(const Sample& s) {
    data_[head_] = s;
    head_ = (head_ + 1) % N;
    if (count_ < N) count_++;
  }

  // i = 0 is the oldest sample, i = size()-1 is the newest
  const Sample& at(int i) const {
    int start = (head_ - count_ + N) % N;
    return data_[(start + i) % N];
  }

  int  size() const { return count_; }
  bool full() const { return count_ == N; }

 private:
  Sample data_[N];
  int head_  = 0;
  int count_ = 0;
};
