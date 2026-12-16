#pragma once
#include "../ImuTypes.h"
#include "../SignalStatistics/SignalStatistics.h"

namespace imu {

struct AccelCalibration {
  Vec3 offsetG;
  Vec3 scale{1, 1, 1};

  bool valid() const;
  Vec3 apply(Vec3 raw) const;
};

struct CalibrationData {
  AccelCalibration accel;
  Vec3 gyroBiasDps;
  bool accelConfirmed = false, gyroConfirmed = false;
  float gyroBiasTemperatureC = NAN;
};

enum class CalibrationState : uint8_t { Idle, Checking, Collecting, Complete, Timeout, Cancelled };
enum class CalibrationIssue : uint8_t {
  None, Offline, I2c, Gap, Motion, Gravity, AccelNoise, GyroNoise, SensorData, Timeout, Count
};

struct CalibrationDiagnostics {
  CalibrationIssue last = CalibrationIssue::None;
  uint32_t events[static_cast<unsigned>(CalibrationIssue::Count)]{};
};

class SensorCalibration {
 public:
  void start(int64_t nowUs);
  void cancel();
  void interrupt();
  bool update(const Sample& sample, uint32_t skipped = 0);
  bool setAccelerometer(const AccelCalibration& calibration);
  bool load(const CalibrationData& calibration);
  const CalibrationData& data() const { return data_; }
  CalibrationState state() const { return state_; }
  unsigned collected() const { return count_; }
  bool active() const { return state_ == CalibrationState::Checking || state_ == CalibrationState::Collecting; }
  const CalibrationDiagnostics& diagnostics() const { return diagnostics_; }

 private:
  CalibrationData data_;
  CalibrationState state_ = CalibrationState::Idle;
  CalibrationDiagnostics diagnostics_;
  int64_t deadlineUs_ = 0, lastSampleUs_ = 0, lastFrameUs_ = 0;
  uint32_t lastSequence_ = 0;
  unsigned count_ = 0, missedInWindow_ = 0;
  SignalStatistics accel_[3], gyro_[3], segmentAccel_[3], segmentGyro_[3], temperature_;
  void note(CalibrationIssue issue, uint32_t count = 1);
};

} // namespace imu
