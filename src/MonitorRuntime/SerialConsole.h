#pragma once
#include "MonitorRuntime.h"

namespace monitor {

class SerialConsole {
 public:
  explicit SerialConsole(MonitorRuntime& runtime) : runtime_(runtime) {}
  void begin();
  void poll();

 private:
  void parse();
  void reportReference();
  MonitorRuntime& runtime_;
  Telemetry data_;
  char line_[180]{};
  size_t length_ = 0;
  bool overflow_ = false, development_ = config::kDevelopmentSerial;
  int64_t lastPrintUs_ = 0;
  uint32_t lastCommand_ = 0;
  imu::SampleStatus lastSensor_ = imu::SampleStatus::Offline;
  imu::CalibrationState lastCalibration_ = imu::CalibrationState::Idle;
  ReferenceState lastReference_ = ReferenceState::Idle;
  uint8_t lastAlert_ = 0;
};

} // namespace monitor
