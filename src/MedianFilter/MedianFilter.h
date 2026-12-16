#pragma once
#include <stddef.h>

namespace imu {

class MedianFilter {
 public:
  void reset();
  float update(float value);

 private:
  static constexpr size_t kWindow = 5;
  float values_[kWindow]{};
  size_t index_ = 0, count_ = 0;
};

} // namespace imu
