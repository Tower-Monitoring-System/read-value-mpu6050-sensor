#pragma once
#include "MonitorRuntime.h"
#include "../WiFiManager/WiFiManager.h"

namespace monitor {

class SerialConsole {
 public:
  explicit SerialConsole(MonitorRuntime& runtime) : runtime_(runtime) {}
  void begin();
  void poll();

 private:
  void parse();
  bool parseWifi();
  void reportReference();
  MonitorRuntime& runtime_;
  Telemetry data_;
  char line_[180]{};
  enum class WifiInput : uint8_t { Idle, Ssid, Password };
  WifiInput wifiInput_ = WifiInput::Idle;
  char wifiSsid_[kApSsidMaxBytes + 1]{};
  size_t length_ = 0;
  bool overflow_ = false, development_ = config::kDevelopmentSerial;
  int64_t lastPrintUs_ = 0;
  uint32_t lastCommand_ = 0;
  imu::SampleStatus lastSensor_ = imu::SampleStatus::Offline;
  imu::CalibrationState lastCalibration_ = imu::CalibrationState::Idle;
  ReferenceState lastReference_ = ReferenceState::Idle;
  imu::BaselineState lastBaseline_ = imu::BaselineState::Idle;
  uint8_t lastAlert_ = 0;
};

} // namespace monitor
