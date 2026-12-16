#include "TemperatureCompensation.h"

namespace imu {

bool TemperatureCompensation::configure(const TemperatureModel& model) {
  if (!isfinite(model.referenceC) || !isfinite(model.minimumC) ||
      !isfinite(model.maximumC) || model.minimumC >= model.maximumC ||
      model.referenceC < model.minimumC || model.referenceC > model.maximumC ||
      !finite(model.gyroDpsPerC) || !finite(model.accelerationGPerC)) return false;
  model_ = model;
  enabled_ = true;
  return true;
}

bool TemperatureCompensation::apply(float temperature, float gyroBiasTemperatureC, Vec3& a, Vec3& g) const {
  if (!enabled_ || !isfinite(temperature) || temperature < model_.minimumC ||
      temperature > model_.maximumC || !isfinite(gyroBiasTemperatureC) ||
      gyroBiasTemperatureC < model_.minimumC || gyroBiasTemperatureC > model_.maximumC ||
      !finite(a) || !finite(g)) return false;
  const float dt = temperature - model_.referenceC;
  const float gyroDt = temperature - gyroBiasTemperatureC;
  const Vec3 correctedA{a.x - dt * model_.accelerationGPerC.x,
                        a.y - dt * model_.accelerationGPerC.y,
                        a.z - dt * model_.accelerationGPerC.z};
  const Vec3 correctedG{g.x - gyroDt * model_.gyroDpsPerC.x,
                        g.y - gyroDt * model_.gyroDpsPerC.y,
                        g.z - gyroDt * model_.gyroDpsPerC.z};
  if (!finite(correctedA) || !finite(correctedG)) return false;
  a = correctedA;
  g = correctedG;
  return true;
}

} // namespace imu
