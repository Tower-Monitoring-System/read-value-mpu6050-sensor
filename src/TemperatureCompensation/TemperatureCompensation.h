#pragma once
#include "../ImuTypes.h"

namespace imu {

struct TemperatureModel {
  float referenceC = NAN;
  float minimumC = NAN;
  float maximumC = NAN;
  Vec3 gyroDpsPerC;
  Vec3 accelerationGPerC;
};

class TemperatureCompensation {
 public:
  bool configure(const TemperatureModel& model);
  void disable() { enabled_ = false; }
  bool configured() const { return enabled_; }
  bool apply(float temperatureC, float gyroBiasTemperatureC, Vec3& accelerationG, Vec3& gyroDps) const;

 private:
  TemperatureModel model_;
  bool enabled_ = false;
};

} // namespace imu
