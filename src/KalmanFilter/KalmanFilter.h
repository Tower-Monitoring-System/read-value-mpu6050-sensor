#pragma once

namespace imu {

class KalmanFilter {
 public:
  KalmanFilter(float q, float r);
  bool configure(float q, float r);
  void reset();
  float update(float measurement, float elapsedPeriods = 1.0f);
  float covariance() const { return covariance_; }
  float gain() const { return gain_; }

 private:
  float q_ = 0.001f, r_ = 0.03f;
  float state_ = 0, covariance_ = 0, gain_ = 0;
  bool initialized_ = false;
};

} // namespace imu
