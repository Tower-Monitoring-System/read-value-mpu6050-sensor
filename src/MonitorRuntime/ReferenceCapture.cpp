#include "ReferenceCapture.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace monitor {

StatsView statisticsView(const imu::SignalStatistics& s) {
  return {float(s.mean()), float(s.standardDeviation()), float(s.rms()), float(s.min()),
          float(s.max()), float(s.peakToPeak()), float(s.driftPerHour()), float(s.mae()),
          float(s.rmse()), float(s.maxAbsoluteError()), float(s.meanError()), uint32_t(s.count())};
}

bool validateReference(ReferenceSettings& settings) {
  const auto a = settings.angles;
  if (settings.seconds != 30 && settings.seconds != 60) return false;
  if (!settings.withReference) {
    settings.angles = {};
    settings.totalInferred = false;
    return true;
  }
  const bool roll = isfinite(a.roll), pitch = isfinite(a.pitch), tilt = isfinite(a.tilt);
  if (isinf(a.roll) || isinf(a.pitch) || isinf(a.tilt) ||
      (roll && fabsf(a.roll) > 75) || (pitch && fabsf(a.pitch) > 75) ||
      (tilt && (a.tilt < 0 || a.tilt > 180))) return false;
  if (roll && pitch) {
    const float total = imu::tilt::fromAxes(a.roll, a.pitch).tilt;
    if (settings.totalInferred) settings.angles.tilt = total;
    else if (tilt && fabsf(a.tilt - total) > 0.10f) return false;
  } else {
    settings.totalInferred = false;
  }
  return roll || pitch || isfinite(settings.angles.tilt);
}

bool ReferenceCapture::active() const {
  return record_.state == ReferenceState::Settling || record_.state == ReferenceState::Recording;
}

bool ReferenceCapture::reset() {
  if (active()) return false;
  record_ = {};
  for (auto& stage : axes_)
    for (auto& axis : stage) axis = {};
  return true;
}

bool ReferenceCapture::start(ReferenceRecord record, int64_t nowUs) {
  if (active() || record.stage >= imu::StageCount ||
      (!record.gyroConfirmed && !imu::accelerometerOnly(record.stage)) ||
      !validateReference(record.settings)) return false;
  reset();
  record_ = record;
  record_.startUs = nowUs;
  record_.recordFromUs = nowUs + kReferenceSettleUs;
  record_.state = ReferenceState::Settling;
  return true;
}

void ReferenceCapture::update(const imu::InclinationFrame& frame, int64_t nowUs) {
  if (!active() || nowUs < record_.recordFromUs) return;
  const int64_t deadline = record_.recordFromUs + int64_t(record_.settings.seconds) * 1000000;
  if (nowUs >= deadline) {
    record_.state = ReferenceState::Complete;
    record_.endUs = deadline;
    return;
  }
  record_.state = ReferenceState::Recording;
  ++record_.observed;
  if (frame.dynamic || frame.unsuitablePose) return;
  const auto included = [this](imu::Stage stage) { return record_.gyroConfirmed || imu::accelerometerOnly(stage); };
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    if (!included(static_cast<imu::Stage>(i))) continue;
    const auto a = frame.stages[i];
    if (frame.states[i] != imu::StageState::Ready || !isfinite(a.roll) ||
        !isfinite(a.pitch) || !isfinite(a.tilt)) return;
  }
  const double t = (nowUs - record_.recordFromUs) * 1e-6;
  const auto expected = record_.settings.angles;
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    if (!included(static_cast<imu::Stage>(i))) continue;
    const auto a = frame.stages[i];
    axes_[i][0].add(a.roll, t, expected.roll);
    axes_[i][1].add(a.pitch, t, expected.pitch);
    axes_[i][2].add(a.tilt, t, expected.tilt);
  }
}

bool ReferenceCapture::stop(int64_t nowUs) {
  if (!active()) return false;
  record_.state = ReferenceState::Stopped;
  record_.endUs = nowUs;
  return true;
}

} // namespace monitor
