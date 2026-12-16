#include "MedianFilter.h"
#include <math.h>

namespace imu {

void MedianFilter::reset() {
  index_ = count_ = 0;
}

float MedianFilter::update(float value) {
  if (!isfinite(value)) return NAN;
  values_[index_] = value;
  index_ = (index_ + 1) % kWindow;
  if (count_ < kWindow) ++count_;
  if (count_ < kWindow) return value;

  float sorted[kWindow];
  for (size_t i = 0; i < kWindow; ++i) {
    size_t j = i;
    while (j > 0 && sorted[j - 1] > values_[i]) {
      sorted[j] = sorted[j - 1];
      --j;
    }
    sorted[j] = values_[i];
  }
  return sorted[kWindow / 2];
}

} // namespace imu
