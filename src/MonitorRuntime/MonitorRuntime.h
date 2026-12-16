#pragma once
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include "../MPU6050Driver/MPU6050Driver.h"
#include "../InclinationPipeline/InclinationPipeline.h"

namespace monitor {

enum class Action : uint8_t {
  Baseline, ClearBaseline, Calibrate, CancelCalibration, Select, Dlpf, Reconnect,
  SaveAccel, ResetStats, StartReference, CancelReference, TemperatureModel, FilterParameters
};

struct Command {
  Action action;
  uint8_t argument = 0;
  uint32_t ticket = 0;
  imu::AccelCalibration accel;
  imu::Angles reference;
  imu::TemperatureModel temperature;
  imu::FilterSettings filters;
};

struct StatsView {
  float mean = NAN, sd = NAN, rms = NAN, min = NAN, max = NAN, peakToPeak = NAN, drift = NAN;
  float mae = NAN, rmse = NAN;
  uint32_t count = 0;
};

enum class ReferenceState : uint8_t { Idle, Settling, Recording, Complete, Cancelled };

struct Telemetry {
  imu::Sample sample;
  imu::InclinationFrame angles;
  imu::Stage stage = imu::Final;
  imu::CalibrationState calibrationState = imu::CalibrationState::Idle;
  imu::Vec3 bias;
  ReferenceState referenceState = ReferenceState::Idle;
  StatsView stats[imu::StageCount], referenceStats[imu::StageCount], referenceAxes[2];
  uint32_t calibrationSamples = 0, i2cErrors = 0, dropped = 0, missed = 0, attempts = 0;
  uint32_t accepted = 0, busHz = 0, jitterP95 = 0, jitterP99 = 0, stackFree = 0;
  uint32_t executionUs = 0, maxExecutionUs = 0, latencyUs = 0, maxLatencyUs = 0;
  int32_t jitterUs = 0;
  float periodMinUs = NAN, periodMeanUs = NAN, periodMaxUs = NAN, jitterSdUs = NAN;
  uint32_t commandTicket = 0;
  uint8_t address = 0, dlpf = 0;
  bool commandOk = false, connected = false, accelConfirmed = false, gyroConfirmed = false;
};

class MonitorRuntime {
 public:
  bool begin();
  uint32_t submit(Command command);
  bool snapshot(Telemetry& data) const;
  void serviceStorage();

 private:
  static constexpr uint32_t kStackBytes = 6144;
  static constexpr UBaseType_t kCommandCount = 8;
  static void taskEntry(void* context);
  void run();
  bool execute(const Command& command, int64_t nowUs);
  void sample(int64_t nowUs, uint32_t skipped);
  void updateStatistics(int64_t nowUs);
  void prepareReport();
  void clearStatistics();

  StackType_t taskStack_[kStackBytes / sizeof(StackType_t)]{};
  StaticTask_t taskControl_{};
  StaticQueue_t snapshotControl_{}, commandControl_{}, storageControl_{};
  alignas(Telemetry) uint8_t snapshotMemory_[sizeof(Telemetry)]{};
  alignas(Command) uint8_t commandMemory_[kCommandCount * sizeof(Command)]{};
  alignas(imu::CalibrationData) uint8_t storageMemory_[sizeof(imu::CalibrationData)]{};
  QueueHandle_t snapshotQueue_ = nullptr, commandQueue_ = nullptr, storageQueue_ = nullptr;

  imu::MPU6050Driver driver_{Wire, {config::kSda, config::kScl, config::kI2cHz,
                                    config::kI2cTimeoutMs, config::kMpuAddress, config::kDlpf,
                                    config::kReconnectUs}};
  imu::SensorCalibration calibration_;
  imu::InclinationPipeline pipeline_;
  imu::SignalStatistics stats_[imu::StageCount], referenceStats_[imu::StageCount], referenceAxes_[2];
  imu::SignalStatistics period_, jitter_;
  imu::JitterHistogram jitterHistogram_;
  imu::Angles reference_;
  Telemetry live_;
  uint32_t nextTicket_ = 0, sequence_ = 0, i2cErrorsAtReset_ = 0;
  int64_t previousUs_ = 0, referenceStartUs_ = 0;
  bool taskStarted_ = false;
};

const char* sampleStatus(imu::SampleStatus status);
const char* calibrationStatus(imu::CalibrationState state);
const char* referenceStatus(ReferenceState state);

} // namespace monitor
