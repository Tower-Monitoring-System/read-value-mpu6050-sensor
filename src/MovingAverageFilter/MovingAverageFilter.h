#pragma once
#include "../Config.h"
#include "../ImuTypes.h"

namespace imu {

class MovingAverageFilter {
 public:
  explicit MovingAverageFilter(size_t window = config::kMovingAverageSize);
  void reset();
  Vec3 update(Vec3 gravity);
  bool ready() const { return count_ == window_; }

 private:
  Vec3 values_[config::kMovingAverageSize]{};
  size_t window_, index_ = 0, count_ = 0;
  double sumX_ = 0, sumY_ = 0, sumZ_ = 0;
};

} // namespace imu
