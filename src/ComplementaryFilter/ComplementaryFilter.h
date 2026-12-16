#pragma once
namespace imu {

class ComplementaryFilter {
 public:
  explicit ComplementaryFilter(float alpha);
  bool configure(float alpha);
  void reset();
  float update(float accelAngleDeg, float gyroDps, float dtSeconds);
  bool initialized() const { return initialized_; }
  float angle() const { return angle_; }

 private:
  float alpha_ = 0.98f, angle_ = 0;
  bool initialized_ = false;
};

} // namespace imu
