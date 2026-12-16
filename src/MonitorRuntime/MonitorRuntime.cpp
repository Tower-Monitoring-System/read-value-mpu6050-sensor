#include "MonitorRuntime.h"
#include <Arduino.h>
#include <esp_timer.h>
#include <stdlib.h>
#include "../SensorCalibration/CalibrationStore.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace monitor {
namespace {
constexpr int64_t kSettleUs = 5000000, kReferenceDurationUs = 60000000;

StatsView view(const imu::SignalStatistics& s) {
  return {float(s.mean()), float(s.standardDeviation()), float(s.rms()), float(s.min()),
          float(s.max()), float(s.peakToPeak()), float(s.driftPerHour()), float(s.mae()),
          float(s.rmse()), uint32_t(s.count())};
}
}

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
    if (xQueueReceive(commandQueue_, &command, 0) == pdTRUE) {
      live_.commandOk = execute(command, startedUs);
      live_.commandTicket = command.ticket;
    }
    sample(esp_timer_get_time(), skipped);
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

void MonitorRuntime::clearStatistics() {
  for (auto& s : stats_) s = {};
  for (auto& s : live_.stats) s = {};
  period_ = jitter_ = {};
  jitterHistogram_ = {};
  i2cErrorsAtReset_ = driver_.errors();
  live_.i2cErrors = 0;
  live_.dropped = live_.missed = live_.attempts = live_.accepted = 0;
  live_.maxExecutionUs = live_.maxLatencyUs = 0;
  live_.periodMinUs = live_.periodMeanUs = live_.periodMaxUs = live_.jitterSdUs = NAN;
  live_.jitterP95 = live_.jitterP99 = 0;
  previousUs_ = 0;
}

bool MonitorRuntime::execute(const Command& c, int64_t nowUs) {
  const bool referenceActive = live_.referenceState == ReferenceState::Recording ||
                               live_.referenceState == ReferenceState::Settling;
  switch (c.action) {
    case Action::Baseline:
      return driver_.connected() && nowUs - live_.sample.timeUs <= 3 * config::kSampleIntervalUs / 2 &&
             pipeline_.setBaseline(live_.angles);
    case Action::ClearBaseline:
      pipeline_.clearBaseline();
      return true;
    case Action::Calibrate:
      if (referenceActive || calibration_.state() == imu::CalibrationState::Collecting) return false;
      calibration_.start(nowUs);
      pipeline_.reset();
      return true;
    case Action::CancelCalibration:
      if (calibration_.state() != imu::CalibrationState::Collecting) return false;
      calibration_.cancel();
      return true;
    case Action::Select:
      if (c.argument >= imu::StageCount || referenceActive) return false;
      live_.stage = static_cast<imu::Stage>(c.argument);
      return true;
    case Action::Dlpf:
      if (referenceActive || calibration_.state() == imu::CalibrationState::Collecting ||
          c.argument > 6) return false;
      if (driver_.dlpf() != c.argument) {
        driver_.reconfigure(c.argument);
        calibration_.interrupt();
        pipeline_.reset();
        clearStatistics();
      }
      return true;
    case Action::Reconnect:
      if (referenceActive) return false;
      driver_.reconfigure(driver_.dlpf());
      calibration_.interrupt();
      pipeline_.reset();
      return true;
    case Action::SaveAccel:
      if (referenceActive || calibration_.state() == imu::CalibrationState::Collecting ||
          !calibration_.setAccelerometer(c.accel)) return false;
      pipeline_.clearBaseline();
      pipeline_.reset();
      clearStatistics();
      xQueueOverwrite(storageQueue_, &calibration_.data());
      return true;
    case Action::ResetStats:
      clearStatistics();
      return true;
    case Action::StartReference:
      if (referenceActive || !driver_.connected() || !calibration_.data().gyroConfirmed ||
          calibration_.state() == imu::CalibrationState::Collecting) return false;
      reference_ = c.reference;
      referenceStartUs_ = nowUs + kSettleUs;
      live_.referenceState = ReferenceState::Settling;
      for (auto& s : referenceStats_) s = {};
      for (auto& s : referenceAxes_) s = {};
      for (auto& s : live_.referenceStats) s = {};
      for (auto& s : live_.referenceAxes) s = {};
      return true;
    case Action::CancelReference:
      if (!referenceActive) return false;
      live_.referenceState = ReferenceState::Cancelled;
      return true;
    case Action::TemperatureModel:
      if (referenceActive || !pipeline_.configureTemperature(c.temperature)) return false;
      stats_[imu::TemperatureHybrid] = {};
      live_.stage = imu::TemperatureHybrid;
      return true;
    case Action::FilterParameters:
      if (referenceActive || calibration_.state() == imu::CalibrationState::Collecting ||
          !pipeline_.configure(c.filters)) return false;
      clearStatistics();
      return true;
  }
  return false;
}

void MonitorRuntime::sample(int64_t nowUs, uint32_t skipped) {
  sequence_ += skipped + 1;
  live_.attempts++;
  live_.dropped += skipped;
  live_.missed += skipped;
  if (previousUs_) {
    const int64_t interval = nowUs - previousUs_;
    live_.jitterUs = int32_t(interval - config::kSampleIntervalUs);
    period_.add(interval);
    jitter_.add(live_.jitterUs);
    jitterHistogram_.add(uint32_t(llabs(live_.jitterUs)));
  }
  previousUs_ = nowUs;

  live_.sample = driver_.read(nowUs, sequence_);
  if (live_.sample.status == imu::SampleStatus::Valid) ++live_.accepted;
  else ++live_.dropped;
  live_.connected = driver_.connected();
  live_.address = driver_.address();
  live_.busHz = driver_.busHz();
  live_.dlpf = driver_.dlpf();
  live_.i2cErrors = driver_.errors() - i2cErrorsAtReset_;

  if (skipped && calibration_.state() == imu::CalibrationState::Collecting) calibration_.interrupt();
  if (calibration_.update(live_.sample)) {
    xQueueOverwrite(storageQueue_, &calibration_.data());
    pipeline_.reset();
  }
  live_.calibrationState = calibration_.state();
  live_.calibrationSamples = calibration_.collected();
  live_.bias = calibration_.data().gyroBiasDps;
  live_.gyroConfirmed = calibration_.data().gyroConfirmed;
  live_.accelConfirmed = calibration_.data().accelConfirmed;
  imu::CalibrationData active = calibration_.data();
  if (live_.calibrationState == imu::CalibrationState::Collecting) active.gyroConfirmed = false;
  live_.angles = pipeline_.update(live_.sample, active, live_.stage);
  updateStatistics(nowUs);
  if (live_.attempts % 10 == 1) prepareReport();
}

void MonitorRuntime::updateStatistics(int64_t nowUs) {
  if (live_.referenceState == ReferenceState::Settling && nowUs >= referenceStartUs_) {
    live_.referenceState = ReferenceState::Recording;
  }
  if (live_.referenceState == ReferenceState::Recording &&
      nowUs >= referenceStartUs_ + kReferenceDurationUs) {
    live_.referenceState = ReferenceState::Complete;
    prepareReport();
  }
  if (live_.angles.dynamic || live_.angles.unsuitablePose) return;
  const bool recording = live_.referenceState == ReferenceState::Recording;
  const double t = nowUs * 1e-6;
  const double referenceTime = (nowUs - referenceStartUs_) * 1e-6;
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    const float z = live_.angles.stages[i].tilt;
    stats_[i].add(z, t);
    if (recording && live_.angles.ready) referenceStats_[i].add(z, referenceTime, reference_.tilt);
  }
  if (recording && live_.angles.ready) {
    const imu::Angles a = live_.angles.stages[imu::Final];
    referenceAxes_[0].add(a.roll, referenceTime, reference_.roll);
    referenceAxes_[1].add(a.pitch, referenceTime, reference_.pitch);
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
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    live_.stats[i] = view(stats_[i]);
    live_.referenceStats[i] = view(referenceStats_[i]);
  }
  for (uint8_t i = 0; i < 2; ++i) live_.referenceAxes[i] = view(referenceAxes_[i]);
}

const char* sampleStatus(imu::SampleStatus status) {
  switch (status) {
    case imu::SampleStatus::Valid: return "Connected";
    case imu::SampleStatus::Starting: return "Starting";
    case imu::SampleStatus::Offline: return "Disconnected";
    case imu::SampleStatus::I2cError: return "I2C error";
    case imu::SampleStatus::NotReady: return "No fresh sample";
    case imu::SampleStatus::Saturated: return "Saturated";
  }
  return "Invalid";
}

const char* calibrationStatus(imu::CalibrationState state) {
  switch (state) {
    case imu::CalibrationState::Idle: return "Idle";
    case imu::CalibrationState::Collecting: return "Collecting";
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
    case ReferenceState::Cancelled: return "Cancelled";
  }
  return "Invalid";
}

} // namespace monitor
