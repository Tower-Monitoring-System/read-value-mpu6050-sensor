#include "ComplementaryFilter.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace imu {

ComplementaryFilter::ComplementaryFilter(float alpha) { configure(alpha); }

bool ComplementaryFilter::configure(float alpha) {
  if (!isfinite(alpha) || alpha < 0 || alpha >= 1) return false;
  alpha_ = alpha;
  return true;
}

void ComplementaryFilter::reset() {
  initialized_ = false;
}

float ComplementaryFilter::update(float accelAngle, float gyroRate, float dt) {
  if (!initialized_) {
    if (!isfinite(accelAngle)) return NAN;
    angle_ = tilt::wrap180(accelAngle);
    initialized_ = true;
    return angle_;
  }
  if (!isfinite(dt) || dt < 0 || !isfinite(gyroRate)) return NAN;
  const float prediction = tilt::wrap180(angle_ + gyroRate * dt);
  if (!isfinite(prediction)) return NAN;
  angle_ = isfinite(accelAngle)
               ? tilt::wrap180(prediction + (1 - alpha_) * tilt::wrap180(accelAngle - prediction))
               : prediction;
  return angle_;
}

} // namespace imu
