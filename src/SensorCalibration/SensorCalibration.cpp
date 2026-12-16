#include "SensorCalibration.h"
#include "../Config.h"

namespace imu {
namespace {

bool bounded(Vec3 v, float limit) {
  return finite(v) && fabsf(v.x) <= limit && fabsf(v.y) <= limit && fabsf(v.z) <= limit;
}

bool scaleValid(float v) {
  return isfinite(v) && v >= 0.8f && v <= 1.2f;
}

} // namespace

bool AccelCalibration::valid() const {
  return bounded(offsetG, 0.35f) && scaleValid(scale.x) && scaleValid(scale.y) &&
         scaleValid(scale.z);
}

Vec3 AccelCalibration::apply(Vec3 v) const {
  return {(v.x - offsetG.x) * scale.x, (v.y - offsetG.y) * scale.y,
          (v.z - offsetG.z) * scale.z};
}

bool SensorCalibration::load(const CalibrationData& calibration) {
  if (!calibration.accel.valid() || !bounded(calibration.gyroBiasDps, config::kCalibrationGyroLimitDps) ||
      (calibration.gyroConfirmed && !isfinite(calibration.gyroBiasTemperatureC))) {
    return false;
  }
  data_ = calibration;
  if (!data_.accelConfirmed) data_.accel = {};
  // A boot calibration must confirm zero-rate bias for the current run.
  data_.gyroConfirmed = false;
  return true;
}

bool SensorCalibration::setAccelerometer(const AccelCalibration& calibration) {
  if (!calibration.valid()) return false;
  data_.accel = calibration;
  data_.accelConfirmed = true;
  return true;
}

void SensorCalibration::interrupt() {
  count_ = 0;
  lastSampleUs_ = 0;
  temperature_ = {};
  for (unsigned i = 0; i < 3; ++i) {
    accel_[i] = gyro_[i] = segmentAccel_[i] = segmentGyro_[i] = {};
  }
}

void SensorCalibration::start(int64_t nowUs) {
  interrupt();
  deadlineUs_ = nowUs + config::kCalibrationTimeoutUs;
  state_ = CalibrationState::Collecting;
}

void SensorCalibration::cancel() {
  if (state_ == CalibrationState::Collecting) {
    interrupt();
    state_ = CalibrationState::Cancelled;
  }
}

bool SensorCalibration::update(const Sample& sample) {
  if (state_ != CalibrationState::Collecting) return false;
  if (sample.timeUs >= deadlineUs_) {
    interrupt();
    state_ = CalibrationState::Timeout;
    return false;
  }
  if (sample.status != SampleStatus::Valid ||
      !isfinite(sample.temperatureC) ||
      !bounded(sample.gyroDps, config::kCalibrationGyroLimitDps)) {
    if (count_) interrupt();
    return false;
  }

  const Vec3 a = data_.accel.apply(sample.accelerationG);
  const Vec3 g = sample.gyroDps;
  if (!finite(a) || fabsf(magnitude(a) - 1) > config::kCalibrationGravityToleranceG) {
    if (count_) interrupt();
    return false;
  }
  if (count_ && (sample.timeUs <= lastSampleUs_ ||
                 sample.timeUs - lastSampleUs_ > config::kSampleIntervalUs * 3 / 2)) interrupt();
  lastSampleUs_ = sample.timeUs;
  temperature_.add(sample.temperatureC);

  const float aValues[] = {a.x, a.y, a.z};
  const float gValues[] = {g.x, g.y, g.z};
  for (unsigned i = 0; i < 3; ++i) {
    accel_[i].add(aValues[i]);
    gyro_[i].add(gValues[i]);
    segmentAccel_[i].add(aValues[i]);
    segmentGyro_[i].add(gValues[i]);
  }
  ++count_;
  if (count_ % config::kCalibrationMotionWindow == 0 || count_ == config::kCalibrationSamples) {
    for (unsigned i = 0; i < 3; ++i) {
      if (accel_[i].standardDeviation() > config::kCalibrationAccelSdG ||
          gyro_[i].standardDeviation() > config::kCalibrationGyroSdDps ||
          segmentAccel_[i].standardDeviation() > config::kCalibrationAccelSdG ||
          segmentGyro_[i].standardDeviation() > config::kCalibrationGyroSdDps) {
        interrupt();
        return false;
      }
      segmentAccel_[i] = segmentGyro_[i] = {};
    }
  }
  if (count_ < config::kCalibrationSamples) return false;

  data_.gyroBiasDps = {static_cast<float>(gyro_[0].mean()), static_cast<float>(gyro_[1].mean()),
                      static_cast<float>(gyro_[2].mean())};
  data_.gyroConfirmed = true;
  data_.gyroBiasTemperatureC = static_cast<float>(temperature_.mean());
  state_ = CalibrationState::Complete;
  return true;
}

} // namespace imu
