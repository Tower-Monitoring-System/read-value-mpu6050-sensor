#include "ReferenceCapture.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace monitor {

StatsView statisticsView(const imu::SignalStatistics& s) {
  return {float(s.mean()), float(s.standardDeviation()), float(s.rms()), float(s.min()),
          float(s.max()), float(s.peakToPeak()), float(s.driftPerHour()), float(s.mae()),
          float(s.rmse()), uint32_t(s.count())};
}

bool validateReference(ReferenceSettings& settings) {
  const auto a = settings.angles;
  if (!isfinite(a.roll) || !isfinite(a.pitch) || fabsf(a.roll) > 75 || fabsf(a.pitch) > 75 ||
      (settings.seconds != 30 && settings.seconds != 60)) return false;
  const float total = imu::tilt::fromAxes(a.roll, a.pitch).tilt;
  if (!settings.totalInferred)
    return isfinite(a.tilt) && a.tilt >= 0 && a.tilt <= 180 && fabsf(a.tilt - total) <= 0.10f;
  settings.angles.tilt = total;
  return true;
}

bool ReferenceCapture::active() const {
  return record_.state == ReferenceState::Settling || record_.state == ReferenceState::Recording;
}

bool ReferenceCapture::reset() {
  if (active()) return false;
  record_ = {};
  for (auto& axis : axes_) axis = {};
  return true;
}

bool ReferenceCapture::start(ReferenceRecord record, int64_t nowUs) {
  if (active() || record.stage >= imu::StageCount || !validateReference(record.settings)) return false;
  reset();
  record_ = record;
  record_.startUs = nowUs;
  record_.recordFromUs = nowUs + kReferenceSettleUs;
  record_.state = ReferenceState::Settling;
  expected_ = record_.settings.angles;
  if (record.stage == imu::PaperApproximation) {
    const auto paper = imu::tilt::paperAxes(imu::tilt::gravityVector(expected_));
    expected_.roll = paper.roll;
    expected_.pitch = paper.pitch;
  }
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
  const auto stage = record_.stage;
  if (frame.states[stage] != imu::StageState::Ready || frame.dynamic || frame.unsuitablePose) return;
  const auto a = frame.stages[stage];
  if (!isfinite(a.roll) || !isfinite(a.pitch) || !isfinite(a.tilt)) return;
  const double t = (nowUs - record_.recordFromUs) * 1e-6;
  axes_[0].add(a.roll, t, expected_.roll);
  axes_[1].add(a.pitch, t, expected_.pitch);
  axes_[2].add(a.tilt, t, expected_.tilt);
}

bool ReferenceCapture::stop(int64_t nowUs) {
  if (!active()) return false;
  record_.state = ReferenceState::Stopped;
  record_.endUs = nowUs;
  return true;
}

} // namespace monitor
