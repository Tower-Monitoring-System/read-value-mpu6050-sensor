#include "ReferenceCapture.h"
#include "../TiltCalculator/TiltCalculator.h"
#include <string.h>

namespace monitor {

StatsView statisticsView(const imu::SignalStatistics& s) {
  return {float(s.mean()), float(s.standardDeviation()), float(s.rms()), float(s.min()),
          float(s.max()), float(s.peakToPeak()), float(s.driftPerHour()), float(s.mae()),
          float(s.rmse()), float(s.maxAbsoluteError()), float(s.meanError()), uint32_t(s.count())};
}

const char* accuracyModeName(AccuracyMode mode) {
  switch (mode) {
    case AccuracyMode::Absolute: return "absolute";
    case AccuracyMode::Relative: return "relative";
    case AccuracyMode::Auto: return "auto";
  }
  return "unknown";
}

bool parseAccuracyMode(const char* text, AccuracyMode& mode) {
  if (!strcmp(text, "absolute")) mode = AccuracyMode::Absolute;
  else if (!strcmp(text, "relative")) mode = AccuracyMode::Relative;
  else if (!strcmp(text, "auto")) mode = AccuracyMode::Auto;
  else return false;
  return true;
}

AccuracyMode resolveAccuracyMode(AccuracyMode requested, const imu::Baseline& baseline) {
  if (requested != AccuracyMode::Auto) return requested;
  return baseline.valid ? AccuracyMode::Relative : AccuracyMode::Absolute;
}

namespace {
bool validateReference(ReferenceSettings& settings) {
  const auto a = settings.angles;
  if (settings.seconds != 30 && settings.seconds != 60) return false;
  if (!settings.withReference) {
    settings.angles = {};
    settings.totalInferred = false;
    return true;
  }
  const bool relative = settings.mode == AccuracyMode::Relative;
  const float limit = relative ? 180.0f : 75.0f;
  const auto origin = settings.independentOrigin;
  const bool originGiven = !isnan(origin.roll) || !isnan(origin.pitch);
  if (originGiven && (!relative || !isfinite(origin.roll) || !isfinite(origin.pitch) ||
      fabsf(origin.roll) > 180 || fabsf(origin.pitch) > 90)) return false;
  const bool roll = isfinite(a.roll), pitch = isfinite(a.pitch), tilt = isfinite(a.tilt);
  if (isinf(a.roll) || isinf(a.pitch) || isinf(a.tilt) ||
      (roll && fabsf(a.roll) > limit) || (pitch && fabsf(a.pitch) > limit) ||
      (tilt && (a.tilt < 0 || a.tilt > 180))) return false;

  float total = NAN;
  if (roll && pitch && (!relative || originGiven)) {
    if (relative) {
      const imu::Angles current{imu::tilt::wrap180(origin.roll + a.roll), origin.pitch + a.pitch, NAN};
      if (fabsf(current.pitch) > 90) return false;
      total = imu::tilt::separation(imu::tilt::gravityVector(origin), imu::tilt::gravityVector(current));
    } else {
      total = imu::tilt::fromAxes(a.roll, a.pitch).tilt;
    }
  }
  if (isfinite(total)) {
    if (settings.totalInferred) settings.angles.tilt = total;
    else if (tilt && fabsf(a.tilt - total) > 0.10f) return false;
  } else {
    settings.totalInferred = false;
  }
  return roll || pitch || isfinite(settings.angles.tilt);
}
} // namespace

bool ReferenceCapture::active() const {
  return record_.state == ReferenceState::Settling || record_.state == ReferenceState::Recording;
}

bool ReferenceCapture::reset() {
  if (active()) return false;
  record_ = {};
  lastObservedUs_ = 0;
  for (auto& stage : axes_)
    for (auto& axis : stage) axis = {};
  return true;
}

bool ReferenceCapture::start(ReferenceRecord record, int64_t nowUs) {
  if (active() || record.stage >= imu::StageCount) return false;
  record.settings.mode = resolveAccuracyMode(record.settings.mode, record.baseline);
  record.stages = record.gyroConfirmed ? imu::kAllStages : imu::kAccelStages;
  if (record.settings.mode == AccuracyMode::Relative) record.stages &= record.baseline.valid;
  if (!(record.stages & imu::stageBit(record.stage)) || !validateReference(record.settings)) return false;
  reset();
  record_ = record;
  record_.startUs = nowUs;
  record_.recordFromUs = nowUs + kReferenceSettleUs;
  lastObservedUs_ = record_.recordFromUs - 1;
  record_.state = ReferenceState::Settling;
  return true;
}

void ReferenceCapture::update(const imu::InclinationFrame& frame, int64_t nowUs) {
  if (!active() || nowUs < record_.recordFromUs || nowUs <= lastObservedUs_) return;
  const int64_t deadline = record_.recordFromUs + int64_t(record_.settings.seconds) * 1000000;
  if (nowUs >= deadline) {
    record_.state = ReferenceState::Complete;
    record_.endUs = deadline;
    return;
  }
  record_.state = ReferenceState::Recording;
  lastObservedUs_ = nowUs;
  ++record_.observed;
  if (frame.gap || frame.dynamic || frame.unsuitablePose) return;
  imu::Angles values[imu::StageCount];
  const bool relative = record_.settings.mode == AccuracyMode::Relative;
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    const auto stage = static_cast<imu::Stage>(i);
    if (!(record_.stages & imu::stageBit(stage))) continue;
    const auto a = relative ? record_.baseline.relative(stage, frame.stages[i]) : frame.stages[i];
    if (frame.states[i] != imu::StageState::Ready || !isfinite(a.roll) ||
        !isfinite(a.pitch) || !isfinite(a.tilt)) return;
    values[i] = a;
  }
  const double t = (nowUs - record_.recordFromUs) * 1e-6;
  const auto expected = record_.settings.angles;
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    if (!(record_.stages & imu::stageBit(static_cast<imu::Stage>(i)))) continue;
    const auto a = values[i];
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
