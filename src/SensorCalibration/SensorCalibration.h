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

enum class CalibrationState : uint8_t { Idle, Collecting, Complete, Timeout, Cancelled };

class SensorCalibration {
 public:
  void start(int64_t nowUs);
  void cancel();
  void interrupt();
  bool update(const Sample& sample);
  bool setAccelerometer(const AccelCalibration& calibration);
  bool load(const CalibrationData& calibration);
  const CalibrationData& data() const { return data_; }
  CalibrationState state() const { return state_; }
  unsigned collected() const { return count_; }

 private:
  CalibrationData data_;
  CalibrationState state_ = CalibrationState::Idle;
  int64_t deadlineUs_ = 0, lastSampleUs_ = 0;
  unsigned count_ = 0;
  SignalStatistics accel_[3], gyro_[3], segmentAccel_[3], segmentGyro_[3], temperature_;
};

} // namespace imu
