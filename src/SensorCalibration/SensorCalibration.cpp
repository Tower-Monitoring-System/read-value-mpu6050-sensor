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
  count_ = missedInWindow_ = 0;
  lastSampleUs_ = 0;
  if (active()) state_ = CalibrationState::Checking;
  temperature_ = {};
  for (unsigned i = 0; i < 3; ++i) {
    accel_[i] = gyro_[i] = segmentAccel_[i] = segmentGyro_[i] = {};
  }
}

void SensorCalibration::start(int64_t nowUs) {
  state_ = CalibrationState::Checking;
  interrupt();
  diagnostics_ = {};
  lastFrameUs_ = 0;
  deadlineUs_ = nowUs + config::kCalibrationTimeoutUs;
}

void SensorCalibration::cancel() {
  if (active()) {
    interrupt();
    state_ = CalibrationState::Cancelled;
  }
}

void SensorCalibration::note(CalibrationIssue issue, uint32_t count) {
  diagnostics_.last = issue;
  diagnostics_.events[static_cast<unsigned>(issue)] += count;
}

bool SensorCalibration::update(const Sample& sample, uint32_t skipped) {
  if (!active()) return false;
  if (sample.timeUs >= deadlineUs_) {
    ++diagnostics_.events[static_cast<unsigned>(CalibrationIssue::Timeout)];
    if (diagnostics_.last == CalibrationIssue::None) diagnostics_.last = CalibrationIssue::Timeout;
    state_ = CalibrationState::Timeout;
    return false;
  }
  if (lastFrameUs_ && (sample.timeUs <= lastFrameUs_ || sample.sequence == lastSequence_)) {
    note(CalibrationIssue::Gap);
    return false;
  }
  if (lastFrameUs_ && !skipped &&
      (sample.sequence - lastSequence_ != 1 ||
       sample.timeUs - lastFrameUs_ > config::kSampleIntervalUs * 3 / 2)) skipped = 1;
  lastFrameUs_ = sample.timeUs;
  lastSequence_ = sample.sequence;
  if (skipped) {
    note(CalibrationIssue::Gap, skipped);
    missedInWindow_ += skipped;
  }
  if (count_ && sample.timeUs - lastSampleUs_ > config::kCalibrationMaxGapUs) {
    note(CalibrationIssue::Gap);
    interrupt();
  }
  if (sample.status == SampleStatus::Offline || sample.status == SampleStatus::Starting) {
    if (sample.status == SampleStatus::Offline) note(CalibrationIssue::Offline);
    interrupt();
    return false;
  }
  if (sample.status == SampleStatus::NotReady || sample.status == SampleStatus::I2cError) {
    note(sample.status == SampleStatus::I2cError ? CalibrationIssue::I2c : CalibrationIssue::Gap);
    if (++missedInWindow_ > config::kCalibrationMaxMissesPerWindow) interrupt();
    return false;
  }
  if (missedInWindow_ > config::kCalibrationMaxMissesPerWindow) interrupt();
  if (sample.status != SampleStatus::Valid || !isfinite(sample.temperatureC) || !finite(sample.gyroDps)) {
    note(CalibrationIssue::SensorData);
    interrupt();
    return false;
  }
  if (!bounded(sample.gyroDps, config::kCalibrationGyroLimitDps)) {
    note(CalibrationIssue::Motion);
    interrupt();
    return false;
  }

  const Vec3 a = data_.accel.apply(sample.accelerationG);
  const Vec3 g = sample.gyroDps;
  if (!finite(a) || fabsf(magnitude(a) - 1) > config::kCalibrationGravityToleranceG) {
    note(CalibrationIssue::Gravity);
    interrupt();
    return false;
  }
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
    bool accelNoisy = false, gyroNoisy = false;
    for (unsigned i = 0; i < 3; ++i) {
      accelNoisy |= accel_[i].standardDeviation() > config::kCalibrationAccelSdG ||
                    segmentAccel_[i].standardDeviation() > config::kCalibrationAccelSdG;
      gyroNoisy |= gyro_[i].standardDeviation() > config::kCalibrationGyroSdDps ||
                   segmentGyro_[i].standardDeviation() > config::kCalibrationGyroSdDps;
      segmentAccel_[i] = segmentGyro_[i] = {};
    }
    if (accelNoisy || gyroNoisy) {
      if (accelNoisy) note(CalibrationIssue::AccelNoise);
      if (gyroNoisy) note(CalibrationIssue::GyroNoise);
      interrupt();
      return false;
    }
    missedInWindow_ = 0;
    state_ = CalibrationState::Collecting;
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
