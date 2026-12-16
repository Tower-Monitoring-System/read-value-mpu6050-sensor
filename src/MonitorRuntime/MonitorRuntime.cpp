#include "MonitorRuntime.h"
#include <Arduino.h>
#include <esp_timer.h>
#include <stdlib.h>
#include "../SensorCalibration/CalibrationStore.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace monitor {
const char* const kStageNames[imu::StageCount] = {
  "Raw accelerometer", "Calibrated", "Complementary", "Kalman standalone",
  "Complementary + Kalman", "Moving average", "Hybrid final"
};

bool MonitorRuntime::begin() {
  snapshotQueue_ = xQueueCreateStatic(1, sizeof(Telemetry), snapshotMemory_, &snapshotControl_);
  commandQueue_ = xQueueCreateStatic(kCommandCount, sizeof(Command), commandMemory_, &commandControl_);
  storageQueue_ = xQueueCreateStatic(1, sizeof(imu::CalibrationData), storageMemory_, &storageControl_);
  imu::CalibrationData stored;
  if (imu::readCalibration(stored)) {
    Serial.println(calibration_.load(stored) ? "NVS calibration loaded" : "NVS calibration rejected");
  }
  const bool wireReady = driver_.begin();
  taskStarted_ = xTaskCreateStaticPinnedToCore(taskEntry, "mpu-sample", kStackBytes, this, 3,
                                              taskStack_, &taskControl_,
                                              portNUM_PROCESSORS > 1 ? 1 : 0) != nullptr;
  if (!wireReady) Serial.println("MPU6050 I2C controller initialization failed");
  return taskStarted_;
}

void MonitorRuntime::taskEntry(void* context) {
  static_cast<MonitorRuntime*>(context)->run();
}

void MonitorRuntime::run() {
  constexpr TickType_t periodTicks = pdMS_TO_TICKS(config::kSampleIntervalUs / 1000);
  static_assert(periodTicks > 0 &&
                uint64_t(periodTicks) * 1000000 / configTICK_RATE_HZ == config::kSampleIntervalUs,
                "The configured sampling period must be an exact multiple of a FreeRTOS tick");

  TickType_t wake = xTaskGetTickCount();
  int64_t scheduledUs = esp_timer_get_time();
  calibration_.start(scheduledUs);
  // FreeRTOS owns this task until reboot. Each iteration blocks until its next release.
  for (;;) {
    vTaskDelayUntil(&wake, periodTicks);
    scheduledUs += config::kSampleIntervalUs;
    const TickType_t lateTicks = xTaskGetTickCount() - wake;
    const uint32_t skipped = lateTicks / periodTicks;
    wake += skipped * periodTicks;
    scheduledUs += int64_t(skipped) * config::kSampleIntervalUs;

    const int64_t startedUs = esp_timer_get_time();
    Command command{};
    const bool received = xQueueReceive(commandQueue_, &command, 0) == pdTRUE;
    const auto reason = received ? execute(command, startedUs) : CommandReason::Applied;
    sample(esp_timer_get_time(), skipped);
    if (received) {
      live_.commandTicket = command.ticket;
      live_.commands[command.ticket % Telemetry::kReceipts] = {
          command.ticket, reason, live_.stage, live_.dlpf, live_.calibrationState,
          live_.reference.state, live_.angles.baselineSet, live_.angles.baselineCapture.state};
    }
    const int64_t finishedUs = esp_timer_get_time();
    live_.executionUs = uint32_t(finishedUs - startedUs);
    live_.latencyUs = finishedUs > scheduledUs ? uint32_t(finishedUs - scheduledUs) : 0;
    if (live_.executionUs > live_.maxExecutionUs) live_.maxExecutionUs = live_.executionUs;
    if (live_.latencyUs > live_.maxLatencyUs) live_.maxLatencyUs = live_.latencyUs;
    if (live_.latencyUs > config::kSampleIntervalUs) ++live_.missed;
    xQueueOverwrite(snapshotQueue_, &live_);
  }
}

uint32_t MonitorRuntime::submit(Command command) {
  if (!taskStarted_) return 0;
  if (++nextTicket_ == 0) ++nextTicket_;
  command.ticket = nextTicket_;
  return xQueueSend(commandQueue_, &command, 0) == pdTRUE ? command.ticket : 0;
}

bool MonitorRuntime::snapshot(Telemetry& data) const {
  return snapshotQueue_ && xQueuePeek(snapshotQueue_, &data, 0) == pdTRUE;
}

void MonitorRuntime::serviceStorage() {
  imu::CalibrationData data;
  if (storageQueue_ && xQueueReceive(storageQueue_, &data, 0) == pdTRUE) {
    Serial.println(imu::writeCalibration(data) ? "Calibration saved to NVS" : "Calibration NVS write failed");
  }
}

void MonitorRuntime::clearStageStatistics() {
  for (auto& s : stats_) s = {};
  for (auto& s : live_.stats) s = {};
  for (auto& n : live_.stageSamples) n = 0;
  for (auto& epoch : live_.continuity) ++epoch;
}

void MonitorRuntime::clearStatistics() {
  clearStageStatistics();
  period_ = jitter_ = {};
  jitterHistogram_ = {};
  i2cErrorsAtReset_ = driver_.errors();
  live_.i2cErrors = 0;
  live_.dropped = live_.missed = live_.attempts = live_.accepted = 0;
  live_.startupFrames = live_.notReadyFrames = live_.i2cFailedFrames = live_.skippedSlots = 0;
  live_.maxExecutionUs = live_.maxLatencyUs = 0;
  live_.periodMinUs = live_.periodMeanUs = live_.periodMaxUs = live_.jitterSdUs = NAN;
  live_.jitterP95 = live_.jitterP99 = 0;
  previousUs_ = rateWindowUs_ = 0;
  live_.actualHz = NAN;
  rateWindowAccepted_ = 0;
}

CommandReason MonitorRuntime::execute(const Command& c, int64_t nowUs) {
  using Reason = CommandReason;
  const bool testing = capture_.active();
  const bool takingBaseline = pipeline_.baselineProgress().active();
  switch (c.action) {
    case Action::Baseline:
    case Action::BaselineAccel: {
      if (testing) return Reason::ReferenceActive;
      if (takingBaseline) return Reason::BaselineActive;
      if (calibration_.active()) return Reason::CalibrationActive;
      if (!driver_.connected()) return Reason::SensorUnavailable;
      if (nowUs - live_.sample.timeUs > 3 * config::kSampleIntervalUs / 2 ||
          !imu::hasAcceleration(live_.sample.status)) return Reason::BaselineUnavailable;
      if (!live_.gyroConfirmed && c.action != Action::BaselineAccel) return Reason::BaselineConfirmation;
      const bool fallback = c.action == Action::BaselineAccel;
      const imu::Stage source = fallback && !imu::accelerometerOnly(live_.stage) ? imu::Calibrated : live_.stage;
      if (!pipeline_.startBaseline(live_.angles, nowUs, source, fallback)) return Reason::BaselineUnavailable;
      return Reason::BaselineStarted;
    }
    case Action::ClearBaseline:
      if (testing) return Reason::ReferenceActive;
      pipeline_.clearBaseline();
      return Reason::Applied;
    case Action::CancelBaseline:
      return pipeline_.cancelBaseline() ? Reason::Applied : Reason::BaselineInactive;
    case Action::Calibrate:
    case Action::CalibrateLevel:
      if (testing) return Reason::ReferenceActive;
      if (takingBaseline) return Reason::BaselineActive;
      if (calibration_.active()) return Reason::CalibrationActive;
      if (c.action == Action::CalibrateLevel) {
        const imu::tilt::Mounting mounting{config::kMountingX, config::kMountingY, config::kMountingZ};
        if (!calibration_.startLevel(nowUs, mounting.verticalInSensorFrame())) return Reason::InvalidSetting;
      } else {
        calibration_.start(nowUs);
      }
      return Reason::Applied;
    case Action::CancelCalibration:
      if (!calibration_.active()) return Reason::CalibrationInactive;
      calibration_.cancel();
      return Reason::Applied;
    case Action::Select:
      if (c.argument >= imu::StageCount) return Reason::InvalidSetting;
      live_.stage = static_cast<imu::Stage>(c.argument);
      return Reason::Applied;
    case Action::Dlpf:
      if (c.argument > 6) return Reason::InvalidSetting;
      if (driver_.dlpf() == c.argument) return Reason::Applied;
      if (testing) return Reason::ReferenceActive;
      if (takingBaseline) return Reason::BaselineActive;
      if (calibration_.active()) return Reason::CalibrationActive;
      driver_.reconfigure(c.argument);
      pipeline_.clearBaseline();
      pipeline_.reset();
      clearStageStatistics();
      return Reason::Applied;
    case Action::Reconnect:
      if (testing) return Reason::ReferenceActive;
      if (takingBaseline) return Reason::BaselineActive;
      driver_.reconfigure(driver_.dlpf());
      if (calibration_.active()) calibration_.interrupt();
      pipeline_.reset();
      return Reason::Applied;
    case Action::SaveAccel: {
      if (testing) return Reason::ReferenceActive;
      if (takingBaseline) return Reason::BaselineActive;
      if (calibration_.active()) return Reason::CalibrationActive;
      if (!calibration_.setAccelerometer(c.accel)) return Reason::InvalidSetting;
      pipeline_.clearBaseline(imu::kAllStages & ~imu::stageBit(imu::Raw));
      pipeline_.reset();
      clearStageStatistics();
      const auto stored = calibration_.forStorage();
      xQueueOverwrite(storageQueue_, &stored);
      return Reason::Applied;
    }
    case Action::ResetStats:
      clearStatistics();
      return Reason::Applied;
    case Action::StartReference: {
      if (testing) return Reason::ReferenceActive;
      if (takingBaseline) return Reason::BaselineActive;
      if (calibration_.active()) return Reason::CalibrationActive;
      if (!driver_.connected()) return Reason::SensorUnavailable;
      if (live_.angles.states[live_.stage] != imu::StageState::Ready ||
          live_.angles.dynamic || live_.angles.unsuitablePose) return Reason::StageUnavailable;
      ReferenceRecord record;
      record.settings = c.reference;
      record.stage = live_.stage;
      record.dlpf = driver_.dlpf();
      record.calibration = calibration_.state();
      record.accelConfirmed = calibration_.data().accelConfirmed;
      record.gyroConfirmed = calibration_.data().gyroConfirmed;
      record.baseline = pipeline_.baseline();
      if (resolveAccuracyMode(c.reference.mode, record.baseline) == AccuracyMode::Relative &&
          !record.baseline.has(record.stage)) return Reason::ReferenceBaselineUnavailable;
      return capture_.start(record, nowUs) ? Reason::Applied : Reason::InvalidReference;
    }
    case Action::CancelReference:
      return capture_.stop(nowUs) ? Reason::Applied : Reason::ReferenceInactive;
    case Action::ResetReference:
      return capture_.reset() ? Reason::Applied : Reason::ReferenceActive;
    case Action::FilterParameters:
      if (testing) return Reason::ReferenceActive;
      if (takingBaseline) return Reason::BaselineActive;
      if (calibration_.active()) return Reason::CalibrationActive;
      if (!pipeline_.configure(c.filters)) return Reason::InvalidSetting;
      clearStageStatistics();
      return Reason::Applied;
  }
  return Reason::InvalidSetting;
}

void MonitorRuntime::sample(int64_t nowUs, uint32_t skipped) {
  sequence_ += skipped + 1;
  live_.attempts++;
  live_.dropped += skipped;
  live_.missed += skipped;
  live_.skippedSlots += skipped;
  if (previousUs_) {
    const int64_t interval = nowUs - previousUs_;
    live_.jitterUs = int32_t(interval - config::kSampleIntervalUs);
    period_.add(interval);
    jitter_.add(live_.jitterUs);
    jitterHistogram_.add(uint32_t(llabs(live_.jitterUs)));
  }
  previousUs_ = nowUs;

  live_.sample = driver_.read(nowUs, sequence_);
  switch (live_.sample.status) {
    case imu::SampleStatus::Starting: ++live_.startupFrames; break;
    case imu::SampleStatus::NotReady: ++live_.notReadyFrames; break;
    case imu::SampleStatus::I2cError: ++live_.i2cFailedFrames; break;
    default: break;
  }
  if (imu::hasAcceleration(live_.sample.status)) {
    ++live_.accepted;
    live_.lastValidUs = nowUs;
  } else if (live_.sample.status != imu::SampleStatus::Starting) {
    ++live_.dropped;
  }
  if (!rateWindowUs_) {
    rateWindowUs_ = nowUs;
    rateWindowAccepted_ = live_.accepted;
  } else if (nowUs - rateWindowUs_ >= 1000000) {
    live_.actualHz = double(live_.accepted - rateWindowAccepted_) * 1000000 / (nowUs - rateWindowUs_);
    rateWindowUs_ = nowUs;
    rateWindowAccepted_ = live_.accepted;
  }
  live_.connected = driver_.connected();
  live_.address = live_.connected ? driver_.address() : 0;
  live_.busHz = driver_.busHz();
  live_.dlpf = driver_.dlpf();
  live_.i2cErrors = driver_.errors() - i2cErrorsAtReset_;

  const bool calibrated = calibration_.update(live_.sample, skipped);
  if (calibrated) {
    const auto stored = calibration_.forStorage();
    xQueueOverwrite(storageQueue_, &stored);
    if (calibration_.levelling()) {
      pipeline_.clearBaseline(imu::kAllStages & ~imu::stageBit(imu::Raw));
      pipeline_.reset();
      clearStageStatistics();
    } else {
      pipeline_.clearBaseline(imu::kAllStages & ~imu::kAccelStages);
      pipeline_.resetFusion();
    }
  }
  live_.calibrationState = calibration_.state();
  live_.calibrationSamples = calibration_.collected();
  live_.calibrationIssues = calibration_.diagnostics();
  live_.bias = calibration_.data().gyroBiasDps;
  live_.biasTemperatureC = calibration_.data().gyroBiasTemperatureC;
  live_.gyroConfirmed = calibration_.data().gyroConfirmed;
  live_.gyroSaved = calibration_.storedGyroAvailable();
  live_.calibrating = calibration_.active();
  live_.calibrationStable = calibration_.stabilityValidated();
  live_.accelConfirmed = calibration_.data().accelConfirmed;
  const auto previous = live_.angles;
  live_.angles = pipeline_.update(live_.sample, calibration_.data(), live_.stage);
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    const bool hasData = imu::stageHasData(live_.angles.states[i]);
    const bool recalibrated = calibrated && (calibration_.levelling() || !imu::accelerometerOnly(static_cast<imu::Stage>(i)));
    if (live_.angles.gap || recalibrated || (imu::stageHasData(previous.states[i]) && !hasData))
      ++live_.continuity[i];
    if (hasData) ++live_.stageSamples[i];
  }
  updateStatistics(nowUs);
  const auto before = live_.reference.state;
  capture_.update(live_.angles, nowUs);
  live_.reference = capture_.record();
  if (before != live_.reference.state || live_.attempts % 10 == 1) prepareReport();
}

void MonitorRuntime::updateStatistics(int64_t nowUs) {
  if (live_.angles.dynamic || live_.angles.unsuitablePose) return;
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    if (live_.angles.states[i] == imu::StageState::Ready)
      stats_[i].add(live_.angles.stages[i].tilt, nowUs * 1e-6);
  }
}

void MonitorRuntime::prepareReport() {
  live_.periodMinUs = period_.min();
  live_.periodMeanUs = period_.mean();
  live_.periodMaxUs = period_.max();
  live_.jitterSdUs = jitter_.standardDeviation();
  live_.jitterP95 = jitterHistogram_.percentile(95);
  live_.jitterP99 = jitterHistogram_.percentile(99);
  live_.stackFree = uxTaskGetStackHighWaterMark(nullptr);
  for (uint8_t i = 0; i < imu::StageCount; ++i) live_.stats[i] = statisticsView(stats_[i]);
  for (uint8_t stage = 0; stage < imu::StageCount; ++stage)
    for (uint8_t axis = 0; axis < 3; ++axis)
      live_.referenceAxes[stage][axis] = capture_.axis(static_cast<imu::Stage>(stage), axis);
}

const char* sampleStatus(imu::SampleStatus status) {
  switch (status) {
    case imu::SampleStatus::Valid: return "Connected";
    case imu::SampleStatus::Starting: return "Starting";
    case imu::SampleStatus::Offline: return "Disconnected";
    case imu::SampleStatus::I2cError: return "I2C error";
    case imu::SampleStatus::NotReady: return "No fresh sample";
    case imu::SampleStatus::Saturated: return "Accelerometer saturated";
    case imu::SampleStatus::GyroSaturated: return "Gyroscope saturated";
  }
  return "Invalid";
}

const char* calibrationStatus(imu::CalibrationState state) {
  switch (state) {
    case imu::CalibrationState::Idle: return "Idle";
    case imu::CalibrationState::WaitingSensor: return "Waiting for sensor";
    case imu::CalibrationState::Checking: return "Checking stability";
    case imu::CalibrationState::Collecting: return "Calibrating";
    case imu::CalibrationState::MotionDetected: return "Motion detected";
    case imu::CalibrationState::SampleRejected: return "Sample rejected";
    case imu::CalibrationState::Complete: return "Complete";
    case imu::CalibrationState::Timeout: return "Timeout";
    case imu::CalibrationState::Cancelled: return "Cancelled";
  }
  return "Invalid";
}

const char* referenceStatus(ReferenceState state) {
  switch (state) {
    case ReferenceState::Idle: return "Idle";
    case ReferenceState::Settling: return "Settling";
    case ReferenceState::Recording: return "Recording";
    case ReferenceState::Complete: return "Complete";
    case ReferenceState::Stopped: return "Stopped";
  }
  return "Invalid";
}

const char* baselineStatus(imu::BaselineState state) {
  switch (state) {
    case imu::BaselineState::Idle: return "Idle";
    case imu::BaselineState::WaitingStable: return "Waiting for stable samples";
    case imu::BaselineState::Collecting: return "Collecting";
    case imu::BaselineState::Complete: return "Complete";
    case imu::BaselineState::Timeout: return "Timeout";
    case imu::BaselineState::Cancelled: return "Cancelled";
  }
  return "Invalid";
}

const char* calibrationIssue(imu::CalibrationIssue issue) {
  static constexpr const char* labels[] = {"None", "Sensor offline", "I2C read failure", "Sample gap",
    "Motion detected", "Invalid gravity norm", "Accelerometer noise exceeded", "Gyroscope noise exceeded",
    "Invalid sensor data", "Timeout", "Gyro rate outside bias range", "Level reference out of range"};
  const unsigned index = static_cast<unsigned>(issue);
  return index < sizeof(labels) / sizeof(labels[0]) ? labels[index] : "Unknown";
}

const char* stageStatus(imu::StageState state) {
  static constexpr const char* labels[] = {"Sensor data unavailable", "Invalid accelerometer data",
    "Waiting for gyro calibration", "Invalid gyroscope data", "Dynamic acceleration", "Mounting out of range",
    "Sample gap", "Filter warming up", "Ready", "Gyro prediction", "Axis undefined"};
  return labels[static_cast<unsigned>(state)];
}

const char* commandReason(CommandReason reason) {
  static constexpr const char* labels[] = {"Applied", "Stop the accuracy test first",
    "Gyro calibration is active", "Gyro calibration is not active", "Connect the MPU6050 first",
    "Wait for a fresh measurement from the selected filter", "Confirm the accelerometer-only baseline first",
    "Wait for a ready measurement from the selected filter", "Invalid setting",
    "Reference values are invalid or inconsistent", "Accuracy test is not active",
    "Wait for the baseline capture or cancel it", "Baseline capture is not active",
    "Baseline capture started", "Relative accuracy requires a baseline for the selected filter"};
  return labels[static_cast<unsigned>(reason)];
}

} // namespace monitor
