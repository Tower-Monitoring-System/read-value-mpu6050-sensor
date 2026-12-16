#include "InclinationPipeline.h"
#include <initializer_list>

namespace imu {
namespace {
bool upright(Angles a) {
  return isfinite(a.roll) && fabsf(a.roll) < 90 && fabsf(a.pitch) < config::kMaxFusionPitchDeg;
}
Vec3 subtract(Vec3 a, Vec3 b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}
float periods(int64_t previous, int64_t now) {
  return previous ? (now - previous) / static_cast<float>(config::kSampleIntervalUs) : 1.0f;
}
}

InclinationPipeline::InclinationPipeline(const FilterSettings& s)
    : settings_(s), roll_(s.alpha), pitch_(s.alpha), standalone_(s.q, s.r), hybrid_(s.q, s.r),
      accelWindow_(s.window), fusionWindow_(s.window) {
  if (!settings_.mounting.valid()) settings_.mounting = {};
}

bool InclinationPipeline::configure(const FilterSettings& s) {
  if (!isfinite(s.alpha) || s.alpha < 0 || s.alpha >= 1 || !isfinite(s.q) || s.q < 0 ||
      !isfinite(s.r) || s.r <= 0 || !isfinite(s.thresholdDeg) || s.thresholdDeg <= 0 ||
      !s.window || s.window > config::kMovingAverageSize || !s.mounting.valid()) return false;
  settings_ = s;
  roll_.configure(s.alpha);
  pitch_.configure(s.alpha);
  standalone_.configure(s.q, s.r);
  hybrid_.configure(s.q, s.r);
  accelWindow_ = Window(s.window);
  fusionWindow_ = Window(s.window);
  clearBaseline();
  reset();
  return true;
}

Angles InclinationPipeline::Window::update(Angles a) {
  const Angles averaged{x.update(a.roll), y.update(a.pitch), z.update(a.tilt)};
  return z.ready() ? averaged : Angles{};
}

void InclinationPipeline::resetFusion() {
  lastFusionGravityUs_ = 0;
  roll_.reset();
  pitch_.reset();
  hybrid_.reset();
  fusionWindow_.reset();
  stationarySamples_ = 0;
}

void InclinationPipeline::reset() {
  haveSample_ = false;
  lastGravityUs_ = 0;
  standalone_.reset();
  accelWindow_.reset();
  resetFusion();
}

bool InclinationPipeline::setBaseline(const InclinationFrame& f, Stage source, bool accelFallback) {
  if (source >= StageCount || !f.stable || f.states[source] != StageState::Ready ||
      !upright(f.stages[source]) || (accelFallback && !accelerometerOnly(source))) return false;
  baselineAngles_ = f.stages[source];
  baselineGravity_ = tilt::gravityVector(baselineAngles_);
  baselineSource_ = source;
  baselineFallback_ = accelFallback;
  baselineSet_ = true;
  return true;
}

void InclinationPipeline::clearBaseline() { baselineSet_ = false; }

Angles InclinationPipeline::relativeToBaseline(Angles current) const {
  return {tilt::wrap180(current.roll - baselineAngles_.roll), current.pitch - baselineAngles_.pitch,
          tilt::separation(baselineGravity_, tilt::gravityVector(current))};
}

void InclinationPipeline::evaluateStationary(Vec3 direction, Vec3 gyro, bool confirmed, bool valid) {
  if (!valid || (confirmed && magnitude(gyro) > config::kBaselineRateDps)) {
    stationarySamples_ = 0;
    return;
  }
  if (!stationarySamples_ ||
      magnitude(subtract(direction, stationaryGravity_)) > config::kBaselineGravityChange ||
      (!confirmed && magnitude(subtract(gyro, stationaryGyro_)) > config::kBaselineRateDps)) {
    stationaryGravity_ = direction;
    stationaryGyro_ = gyro;
    stationarySamples_ = 1;
  } else if (stationarySamples_ < config::kBaselineStableSamples) {
    ++stationarySamples_;
  }
}

InclinationFrame InclinationPipeline::update(const Sample& s, const CalibrationData& c, Stage selected) {
  InclinationFrame out;
  out.baselineSet = baselineSet_;
  out.baselineSource = baselineSource_;
  out.baselineFallback = baselineSet_ && baselineFallback_;
  if (!hasAcceleration(s.status)) {
    if (s.status == SampleStatus::Saturated)
      for (auto& state : out.states) state = StageState::InvalidAcceleration;
    if (haveSample_) {
      accelWindow_.reset();
      fusionWindow_.reset();
      stationarySamples_ = 0;
    }
    return out;
  }

  const int64_t elapsed = haveSample_ ? s.timeUs - lastUs_ : config::kSampleIntervalUs;
  if (haveSample_ && (elapsed <= 0 || s.sequence == lastSequence_)) {
    out.gap = true;
    for (auto& state : out.states) state = StageState::Gap;
    return out;
  }
  if (haveSample_ && (s.sequence - lastSequence_ != 1 || elapsed > 3 * config::kSampleIntervalUs / 2)) {
    out.gap = true;
    accelWindow_.reset();
    fusionWindow_.reset();
    stationarySamples_ = 0;
  }
  if (elapsed > config::kMaxFusionGapUs) reset();
  lastUs_ = s.timeUs;
  lastSequence_ = s.sequence;
  haveSample_ = true;

  const Vec3 a = settings_.mounting.apply(c.accel.apply(s.accelerationG));
  out.stages[Raw] = tilt::fromGravity(settings_.mounting.apply(s.accelerationG));
  const Angles acc = out.stages[Calibrated] = tilt::fromGravity(a);
  for (const Stage stage : {Raw, Calibrated}) {
    const auto value = out.stages[stage];
    out.states[stage] = !isfinite(value.tilt) ? StageState::InvalidAcceleration
                      : !isfinite(value.roll) ? StageState::Partial : StageState::Ready;
  }
  const float norm = magnitude(a);
  out.dynamic = !isfinite(norm) || fabsf(norm - 1.0f) > config::kGravityToleranceG;
  out.unsuitablePose = !out.dynamic && !upright(acc);
  const bool trustworthy = !out.dynamic && !out.unsuitablePose;
  const auto geometryState = out.dynamic ? StageState::Dynamic : StageState::Pose;
  if (trustworthy) {
    if (lastGravityUs_ && s.timeUs - lastGravityUs_ > config::kMaxFusionGapUs) standalone_.reset();
    out.stages[StandaloneKalman] = {acc.roll, acc.pitch, standalone_.update(acc.tilt, periods(lastGravityUs_, s.timeUs))};
    out.states[StandaloneKalman] = StageState::Ready;
    out.stages[MovingAverage] = accelWindow_.update(acc);
    out.states[MovingAverage] = isfinite(out.stages[MovingAverage].tilt) ? StageState::Ready : StageState::WarmingUp;
    lastGravityUs_ = s.timeUs;
  } else {
    out.states[StandaloneKalman] = out.states[MovingAverage] = geometryState;
    accelWindow_.reset();
  }

  const Vec3 gyro = settings_.mounting.apply(c.gyroConfirmed ? subtract(s.gyroDps, c.gyroBiasDps) : s.gyroDps);
  const bool gyroValid = s.status == SampleStatus::Valid && finite(gyro);
  const float invNorm = trustworthy ? 1.0f / norm : 0.0f;
  evaluateStationary({a.x * invNorm, a.y * invNorm, a.z * invNorm}, gyro, c.gyroConfirmed,
                     trustworthy && gyroValid);
  out.stable = stationarySamples_ >= config::kBaselineStableSamples;

  const auto fusionState = !c.gyroConfirmed ? StageState::WaitingForGyro
                         : !gyroValid ? StageState::InvalidGyro
                         : trustworthy ? StageState::WarmingUp : geometryState;
  out.states[Complementary] = out.states[Hybrid] = out.states[Final] = fusionState;
  if (c.gyroConfirmed && gyroValid && !out.unsuitablePose) {
    if (lastFusionGravityUs_ && s.timeUs - lastFusionGravityUs_ > config::kMaxFusionGapUs) {
      roll_.reset(); pitch_.reset(); hybrid_.reset(); fusionWindow_.reset();
      lastFusionGravityUs_ = 0;
    }
    const Vec3 rate = roll_.initialized() && pitch_.initialized()
                          ? tilt::eulerRates(roll_.angle(), pitch_.angle(), gyro) : gyro;
    // A missing sample provides no integral of its angular velocity.
    const float dt = out.gap ? 0.0f : elapsed * 1e-6f;
    const float x = roll_.update(trustworthy ? acc.roll : NAN, rate.x, dt);
    const float y = pitch_.update(trustworthy ? acc.pitch : NAN, rate.y, dt);
    const Angles fused = tilt::fromAxes(x, y);
    if (upright(fused)) {
      out.stages[Complementary] = fused;
      out.states[Complementary] = trustworthy ? StageState::Ready : StageState::Prediction;
      if (trustworthy) {
        out.stages[Hybrid] = {x, y, hybrid_.update(fused.tilt, periods(lastFusionGravityUs_, s.timeUs))};
        out.states[Hybrid] = StageState::Ready;
        out.stages[Final] = fusionWindow_.update(out.stages[Hybrid]);
        out.ready = isfinite(out.stages[Final].tilt);
        out.states[Final] = out.ready ? StageState::Ready : StageState::WarmingUp;
        lastFusionGravityUs_ = s.timeUs;
      } else {
        out.gyroPrediction = true;
        fusionWindow_.reset();
      }
    } else {
      if (trustworthy) out.states[Complementary] = out.states[Hybrid] = out.states[Final] = StageState::Pose;
      roll_.reset(); pitch_.reset(); hybrid_.reset(); fusionWindow_.reset();
    }
  } else {
    roll_.reset(); pitch_.reset(); hybrid_.reset(); fusionWindow_.reset();
    lastFusionGravityUs_ = 0;
  }

  if (baselineSet_ && selected < StageCount && out.states[selected] == StageState::Ready &&
      trustworthy && upright(out.stages[selected])) out.relative = relativeToBaseline(out.stages[selected]);
  if (baselineSet_ && out.ready) {
    const auto final = out.stages[Final];
    const float threshold = settings_.thresholdDeg;
    out.alertReady = isfinite(threshold) && threshold > 0;
    if (out.alertReady) {
      if (fabsf(tilt::wrap180(final.roll - baselineAngles_.roll)) >= threshold) out.alertAxes |= 1;
      if (fabsf(final.pitch - baselineAngles_.pitch) >= threshold) out.alertAxes |= 2;
      if (fabsf(final.tilt - baselineAngles_.tilt) >= threshold) out.alertAxes |= 4;
    }
  }
  return out;
}

} // namespace imu
