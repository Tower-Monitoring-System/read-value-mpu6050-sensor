#include "KalmanFilter.h"
#include "../Config.h"
#include <math.h>

namespace imu {

KalmanFilter::KalmanFilter(float q, float r)
    : q_(config::kKalmanDefaults.q), r_(config::kKalmanDefaults.r) {
  configure(q, r);
}

bool KalmanFilter::configure(float q, float r) {
  if (!config::KalmanParameters{q, r}.valid()) return false;
  q_ = q;
  r_ = r;
  reset();
  return true;
}

void KalmanFilter::reset() {
  initialized_ = false;
  covariance_ = gain_ = 0;
}

float KalmanFilter::update(float measurement, float elapsedPeriods) {
  if (!isfinite(measurement) || !isfinite(elapsedPeriods) || elapsedPeriods <= 0) return NAN;
  if (!initialized_) {
    initialized_ = true;
    state_ = measurement;
    covariance_ = r_;
    return state_;
  }
  const double predictedCovariance = covariance_ + static_cast<double>(q_) * elapsedPeriods;
  gain_ = static_cast<float>(predictedCovariance / (predictedCovariance + r_));
  if (gain_ == 1.0f) state_ = measurement;
  else state_ = static_cast<float>(state_ + gain_ * (static_cast<double>(measurement) - state_));
  covariance_ = gain_ * r_; // Algebraically (1-K)*P, without cancellation when K rounds to 1.
  return state_;
}

} // namespace imu
