#pragma once
#include "../InclinationPipeline/InclinationPipeline.h"

namespace monitor {

struct StatsView {
  float mean = NAN, sd = NAN, rms = NAN, min = NAN, max = NAN, peakToPeak = NAN, drift = NAN;
  float mae = NAN, rmse = NAN, maxError = NAN, meanError = NAN;
  uint32_t count = 0;
};

StatsView statisticsView(const imu::SignalStatistics& stats);

enum class ReferenceState : uint8_t { Idle, Settling, Recording, Complete, Stopped };
constexpr int64_t kReferenceSettleUs = 5000000;

struct ReferenceSettings {
  imu::Angles angles;
  unsigned seconds = 60;
  bool totalInferred = true;
  bool withReference = true;
};

struct ReferenceRecord {
  ReferenceSettings settings;
  ReferenceState state = ReferenceState::Idle;
  imu::Stage stage = imu::Final;
  imu::CalibrationState calibration = imu::CalibrationState::Idle;
  uint8_t dlpf = 0;
  bool accelConfirmed = false, gyroConfirmed = false;
  int64_t startUs = 0, recordFromUs = 0, endUs = 0;
  uint32_t observed = 0;
};

bool validateReference(ReferenceSettings& settings);

class ReferenceCapture {
 public:
  bool start(ReferenceRecord record, int64_t nowUs);
  void update(const imu::InclinationFrame& frame, int64_t nowUs);
  bool stop(int64_t nowUs);
  bool reset();
  bool active() const;
  const ReferenceRecord& record() const { return record_; }
  StatsView axis(imu::Stage stage, unsigned i) const { return statisticsView(axes_[stage][i]); }
  StatsView axis(unsigned i) const { return axis(record_.stage, i); }

 private:
  ReferenceRecord record_;
  imu::SignalStatistics axes_[imu::StageCount][3];
};

} // namespace monitor
