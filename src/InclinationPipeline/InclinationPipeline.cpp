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
  return previous >= 0 ? (now - previous) / static_cast<float>(config::kSampleIntervalUs) : 1.0f;
}
bool differs(config::KalmanParameters a, config::KalmanParameters b) {
  return a.q != b.q || a.r != b.r;
}
} // namespace

InclinationPipeline::InclinationPipeline(const FilterSettings& s) {
  if (!settings_.mounting.valid()) settings_.mounting = {};
  configure(s);
}

bool InclinationPipeline::configure(const FilterSettings& s) {
  if (!isfinite(s.alpha) || s.alpha < 0 || s.alpha >= 1 || !s.standaloneRoll.valid() ||
      !s.standalonePitch.valid() || !s.hybridRoll.valid() || !s.hybridPitch.valid() ||
      !isfinite(s.thresholdDeg) || s.thresholdDeg <= 0 ||
      !s.window || s.window > config::kMovingAverageSize || !s.mounting.valid()) return false;

  StageMask affected = 0;
  if (s.window != settings_.window) {
    accelWindow_ = Window(s.window);
    finalRoll_ = MovingAverageFilter(s.window);
    finalPitch_ = MovingAverageFilter(s.window);
    affected |= stageBit(MovingAverage) | stageBit(Final);
  }
  if (differs(s.standaloneRoll, settings_.standaloneRoll) || differs(s.standalonePitch, settings_.standalonePitch)) {
    standaloneRoll_.configure(s.standaloneRoll.q, s.standaloneRoll.r);
    standalonePitch_.configure(s.standalonePitch.q, s.standalonePitch.r);
    lastGravityUs_ = -1;
    affected |= stageBit(StandaloneKalman);
  }
  if (differs(s.hybridRoll, settings_.hybridRoll) || differs(s.hybridPitch, settings_.hybridPitch)) {
    hybridRoll_.configure(s.hybridRoll.q, s.hybridRoll.r);
    hybridPitch_.configure(s.hybridPitch.q, s.hybridPitch.r);
    resetFinalWindow();
    affected |= stageBit(Hybrid) | stageBit(Final);
  }
  if (s.alpha != settings_.alpha) {
    roll_.configure(s.alpha);
    pitch_.configure(s.alpha);
    resetFusion();
    affected |= kAllStages & ~kAccelStages;
  }
  if (s.mounting.x != settings_.mounting.x || s.mounting.y != settings_.mounting.y ||
      s.mounting.z != settings_.mounting.z) {
    reset();
    affected = kAllStages;
  }
  settings_ = s;
  if (affected) clearBaseline(affected);
  return true;
}

Angles InclinationPipeline::Window::update(Angles a) {
  const Angles averaged{x.update(a.roll), y.update(a.pitch), z.update(a.tilt)};
  return z.ready() ? averaged : Angles{};
}

void InclinationPipeline::resetFinalWindow() {
  finalRoll_.reset();
  finalPitch_.reset();
}

void InclinationPipeline::resetFusedOrientation() {
  lastFusionGravityUs_ = -1;
  roll_.reset();
  pitch_.reset();
  hybridRoll_.reset();
  hybridPitch_.reset();
  resetFinalWindow();
}

void InclinationPipeline::resetFusion() {
  resetFusedOrientation();
  stationarySamples_ = 0;
}

void InclinationPipeline::reset() {
  haveSample_ = false;
  lastGravityUs_ = -1;
  standaloneRoll_.reset();
  standalonePitch_.reset();
  accelWindow_.reset();
  resetFusion();
}

Angles Baseline::relative(Stage stage, Angles current) const {
  if (!has(stage)) return {};
  return {tilt::wrap180(current.roll - angles[stage].roll), current.pitch - angles[stage].pitch,
          tilt::separation(gravity[stage], tilt::gravityVector(current))};
}

bool InclinationPipeline::startBaseline(const InclinationFrame& f, int64_t nowUs, Stage source,
                                        bool accelFallback) {
  if (capture_.active() || source >= StageCount || f.states[source] != StageState::Ready ||
      !upright(f.stages[source]) || (accelFallback && !accelerometerOnly(source))) return false;
  captureStages_ = 0;
  for (uint8_t i = 0; i < StageCount; ++i) {
    const auto stage = static_cast<Stage>(i);
    if ((!accelFallback || accelerometerOnly(stage)) && f.states[i] == StageState::Ready &&
        upright(f.stages[i])) captureStages_ |= stageBit(stage);
  }
  captureSource_ = source;
  captureFallback_ = accelFallback;
  captureAnchored_ = false;
  captureDeadlineUs_ = nowUs + int64_t(config::kBaselineCaptureTimeoutMs) * 1000;
  restartBaselineWindow();
  return true;
}

bool InclinationPipeline::cancelBaseline() {
  if (!capture_.active()) return false;
  capture_.state = BaselineState::Cancelled;
  return true;
}

void InclinationPipeline::clearBaseline(StageMask affected) {
  const bool cancelled = cancelBaseline();
  baseline_.valid &= ~affected;
  if (!baseline_.valid) {
    baseline_ = {};
    if (!cancelled) capture_ = {};
  }
}

void InclinationPipeline::restartBaselineWindow() {
  for (auto& sum : captureSum_) sum = {};
  captureEvidenceUs_ = 0;
  capture_ = {BaselineState::WaitingStable, 0};
}

bool InclinationPipeline::finishBaseline(int64_t nowUs) {
  Baseline next;
  next.source = captureSource_;
  next.accelFallback = captureFallback_;
  next.capturedUs = nowUs;
  const double inverse = 1.0 / capture_.accepted;
  for (uint8_t i = 0; i < StageCount; ++i) {
    const auto stage = static_cast<Stage>(i);
    if (!(captureStages_ & stageBit(stage))) continue;
    const auto& sum = captureSum_[i];
    const Vec3 vector{float(sum.gx * inverse), float(sum.gy * inverse), float(sum.gz * inverse)};
    const float norm = magnitude(vector);
    const Angles angles{tilt::wrap180(sum.firstRoll + float(sum.rollDelta * inverse)),
                        float(sum.pitch * inverse), float(sum.tilt * inverse)};
    if (!isfinite(norm) || norm < 0.95f || !upright(angles) ||
        !isfinite(angles.tilt) || angles.tilt < 0 || angles.tilt > 180) return false;
    next.gravity[i] = {vector.x / norm, vector.y / norm, vector.z / norm};
    next.angles[i] = angles;
    next.valid |= stageBit(stage);
  }
  baseline_ = next;
  return true;
}

void InclinationPipeline::updateBaseline(const InclinationFrame& frame,
                                         const BaselineObservation& obs, int64_t nowUs) {
  if (!capture_.active()) return;
  if (nowUs >= captureDeadlineUs_) {
    capture_.state = BaselineState::Timeout;
    return;
  }
  if (capture_.accepted && (frame.dynamic || frame.unsuitablePose || obs.saturated ||
                           nowUs - captureEvidenceUs_ > config::kBaselineMaxUnobservedUs))
    restartBaselineWindow();
  if (!obs.usable) return;

  // Keep the original capture direction even after discarding a window affected by motion.
  const bool moving = obs.gyroConfirmed ? magnitude(obs.gyro) > config::kBaselineRateDps :
                      captureAnchored_ && magnitude(subtract(obs.gyro, captureGyro_)) > config::kBaselineRateDps;
  if (moving || (captureAnchored_ &&
                 magnitude(subtract(obs.gravity, captureGravity_)) > config::kBaselineGravityChange)) {
    if (capture_.accepted) restartBaselineWindow();
    return;
  }
  captureEvidenceUs_ = nowUs;
  if (!frame.stable) return;

  for (uint8_t i = 0; i < StageCount; ++i)
    if ((captureStages_ & stageBit(static_cast<Stage>(i))) &&
        (frame.states[i] != StageState::Ready || !upright(frame.stages[i]) ||
         !isfinite(frame.stages[i].tilt))) return;

  if (!captureAnchored_) {
    captureAnchored_ = true;
    captureGravity_ = obs.gravity;
    captureGyro_ = obs.gyro;
  }
  for (uint8_t i = 0; i < StageCount; ++i) {
    if (!(captureStages_ & stageBit(static_cast<Stage>(i)))) continue;
    const auto a = frame.stages[i];
    auto& sum = captureSum_[i];
    if (!capture_.accepted) sum.firstRoll = a.roll;
    const auto gravity = tilt::gravityVector(a);
    sum.rollDelta += tilt::wrap180(a.roll - sum.firstRoll);
    sum.pitch += a.pitch;
    sum.tilt += a.tilt;
    sum.gx += gravity.x;
    sum.gy += gravity.y;
    sum.gz += gravity.z;
  }
  capture_.state = BaselineState::Collecting;
  if (++capture_.accepted == config::kBaselineCaptureSamples) {
    if (finishBaseline(nowUs)) capture_.state = BaselineState::Complete;
    else restartBaselineWindow();
  }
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

InclinationFrame InclinationPipeline::measure(const Sample& s, const CalibrationData& c,
                                              BaselineObservation& observation) {
  InclinationFrame out;
  observation.saturated = s.status == SampleStatus::Saturated || s.status == SampleStatus::GyroSaturated;
  if (!hasAcceleration(s.status)) {
    if (s.status == SampleStatus::Saturated)
      for (auto& state : out.states) state = StageState::InvalidAcceleration;
    if (haveSample_) {
      accelWindow_.reset();
      resetFinalWindow();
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
    resetFinalWindow();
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
    if (lastGravityUs_ >= 0 && s.timeUs - lastGravityUs_ > config::kMaxFusionGapUs) {
      standaloneRoll_.reset();
      standalonePitch_.reset();
    }
    const float dtPeriods = periods(lastGravityUs_, s.timeUs);
    const auto standalone = tilt::fromAxes(standaloneRoll_.update(acc.roll, dtPeriods),
                                           standalonePitch_.update(acc.pitch, dtPeriods));
    if (isfinite(standalone.tilt)) out.stages[StandaloneKalman] = standalone;
    out.states[StandaloneKalman] = isfinite(standalone.tilt) ? StageState::Ready : StageState::WarmingUp;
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
  observation.gravity = {a.x * invNorm, a.y * invNorm, a.z * invNorm};
  observation.gyro = gyro;
  observation.usable = trustworthy && gyroValid;
  observation.gyroConfirmed = c.gyroConfirmed;
  evaluateStationary(observation.gravity, gyro, c.gyroConfirmed, observation.usable);
  out.stable = stationarySamples_ >= config::kBaselineStableSamples;

  const auto fusionState = !c.gyroConfirmed ? StageState::WaitingForGyro
                         : !gyroValid ? StageState::InvalidGyro
                         : trustworthy ? StageState::WarmingUp : geometryState;
  out.states[Complementary] = out.states[Hybrid] = out.states[Final] = fusionState;
  if (c.gyroConfirmed && gyroValid && !out.unsuitablePose) {
    if (lastFusionGravityUs_ >= 0 && s.timeUs - lastFusionGravityUs_ > config::kMaxFusionGapUs)
      resetFusedOrientation();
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
        // Complementary already integrated gyro, so this pass only estimates from its roll and pitch.
        const float dtPeriods = periods(lastFusionGravityUs_, s.timeUs);
        const auto hybrid = tilt::fromAxes(hybridRoll_.update(x, dtPeriods), hybridPitch_.update(y, dtPeriods));
        if (isfinite(hybrid.tilt)) {
          out.stages[Hybrid] = hybrid;
          out.states[Hybrid] = StageState::Ready;
          const float finalX = finalRoll_.update(hybrid.roll);
          const float finalY = finalPitch_.update(hybrid.pitch);
          if (finalRoll_.ready() && finalPitch_.ready()) {
            out.stages[Final] = tilt::fromAxes(finalX, finalY);
            out.ready = isfinite(out.stages[Final].tilt);
            if (out.ready) out.states[Final] = StageState::Ready;
          }
        } else {
          resetFinalWindow();
        }
        lastFusionGravityUs_ = s.timeUs;
      } else {
        out.gyroPrediction = true;
        resetFinalWindow();
      }
    } else {
      if (trustworthy) out.states[Complementary] = out.states[Hybrid] = out.states[Final] = StageState::Pose;
      resetFusedOrientation();
    }
  } else {
    resetFusedOrientation();
  }

  return out;
}

InclinationFrame InclinationPipeline::update(const Sample& s, const CalibrationData& c, Stage selected) {
  BaselineObservation observation;
  auto out = measure(s, c, observation);
  updateBaseline(out, observation, s.timeUs);
  out.baselineCapture = capture_;
  out.baselineStages = baseline_.valid;
  out.baselineSet = baseline_.valid != 0;
  out.baselineSource = baseline_.source;
  out.baselineFallback = out.baselineSet && baseline_.accelFallback;
  if (baseline_.has(selected) && out.states[selected] == StageState::Ready &&
      !out.dynamic && !out.unsuitablePose && upright(out.stages[selected]))
    out.relative = baseline_.relative(selected, out.stages[selected]);
  if (baseline_.has(Final) && out.ready) {
    const auto relative = selected == Final ? out.relative : baseline_.relative(Final, out.stages[Final]);
    const float threshold = settings_.thresholdDeg;
    out.alertReady = isfinite(threshold) && threshold > 0;
    if (out.alertReady) {
      if (fabsf(relative.roll) >= threshold) out.alertAxes |= 1;
      if (fabsf(relative.pitch) >= threshold) out.alertAxes |= 2;
      if (relative.tilt >= threshold) out.alertAxes |= 4;
    }
  }
  return out;
}

} // namespace imu
