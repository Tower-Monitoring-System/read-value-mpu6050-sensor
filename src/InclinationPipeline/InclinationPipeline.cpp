#include "InclinationPipeline.h"
#include "../TiltCalculator/TiltCalculator.h"
#include <initializer_list>

namespace imu {
namespace {
bool plausible(Vec3 a) {
  return finite(a) && fabsf(magnitude(a) - 1.0f) <= config::kGravityToleranceG;
}

bool upright(Angles a) {
  return isfinite(a.roll) && fabsf(a.roll) < 90 && fabsf(a.pitch) < config::kMaxFusionPitchDeg;
}
}

InclinationPipeline::InclinationPipeline(const FilterSettings& s)
    : settings_(s), roll_(s.alpha), pitch_(s.alpha), paperX_(s.alpha), paperY_(s.alpha),
      medianRoll_(s.alpha), medianPitch_(s.alpha),
      temperatureRoll_(s.alpha), temperaturePitch_(s.alpha), standalone_(s.q, s.r),
      hybrid_(s.q, s.r), paper_(s.q, s.r), medianKalman_(s.q, s.r),
      temperatureKalman_(s.q, s.r), xAverage_(s.window), yAverage_(s.window),
      zAverage_(s.window), paperXAverage_(s.window), paperYAverage_(s.window), paperAverage_(s.window),
      medianAverage_(s.window),
      temperatureAverage_(s.window) {}

bool InclinationPipeline::configure(const FilterSettings& s) {
  if (!isfinite(s.alpha) || s.alpha < 0 || s.alpha >= 1 || !isfinite(s.q) || s.q < 0 ||
      !isfinite(s.r) || s.r <= 0 || !isfinite(s.thresholdDeg) || s.thresholdDeg <= 0 ||
      !s.window || s.window > config::kMovingAverageSize) return false;
  settings_ = s;
  for (auto* filter : {&roll_, &pitch_, &paperX_, &paperY_, &medianRoll_, &medianPitch_, &temperatureRoll_,
                       &temperaturePitch_}) filter->configure(s.alpha);
  for (auto* filter : {&standalone_, &hybrid_, &paper_, &medianKalman_, &temperatureKalman_}) {
    filter->configure(s.q, s.r);
  }
  for (auto* filter : {&xAverage_, &yAverage_, &zAverage_, &paperXAverage_, &paperYAverage_,
                       &paperAverage_, &medianAverage_,
                       &temperatureAverage_}) *filter = MovingAverageFilter(s.window);
  clearBaseline();
  reset();
  return true;
}

void InclinationPipeline::resetWindows() {
  xAverage_.reset();
  yAverage_.reset();
  zAverage_.reset();
  paperXAverage_.reset();
  paperYAverage_.reset();
  paperAverage_.reset();
  medianAverage_.reset();
  temperatureAverage_.reset();
}

void InclinationPipeline::resetExperiments() {
  lastExperimentalUs_ = 0;
  for (auto& m : median_) m.reset();
  medianRoll_.reset();
  medianPitch_.reset();
  medianKalman_.reset();
  medianAverage_.reset();
  temperatureRoll_.reset();
  temperaturePitch_.reset();
  temperatureKalman_.reset();
  temperatureAverage_.reset();
}

void InclinationPipeline::reset() {
  haveSample_ = false;
  lastStationaryUs_ = 0;
  roll_.reset();
  pitch_.reset();
  paperX_.reset();
  paperY_.reset();
  standalone_.reset();
  hybrid_.reset();
  paper_.reset();
  resetWindows();
  resetExperiments();
}

bool InclinationPipeline::setBaseline(const InclinationFrame& current) {
  if (!current.ready || current.dynamic || !upright(current.stages[Final])) return false;
  baselineAngles_ = current.stages[Final];
  baselineGravity_ = tilt::gravityVector(baselineAngles_);
  baselineSet_ = true;
  return true;
}

void InclinationPipeline::clearBaseline() { baselineSet_ = false; }

bool InclinationPipeline::configureTemperature(const TemperatureModel& model) {
  if (!temperature_.configure(model)) return false;
  resetExperiments();
  return true;
}

void InclinationPipeline::updateExperiments(Stage stage, float dt, float periods, Vec3 a, Vec3 g,
                                            float temperatureC, float gyroBiasTemperatureC,
                                            InclinationFrame& frame) {
  if (stage != MedianHybrid && stage != TemperatureHybrid) return;
  if (stage == MedianHybrid) {
    const Vec3 m{median_[0].update(a.x), median_[1].update(a.y), median_[2].update(a.z)};
    const Angles acc = tilt::fromGravity(m);
    if (!upright(acc)) {
      resetExperiments();
      return;
    }
    const float x = medianRoll_.update(acc.roll, g.x, dt);
    const float y = medianPitch_.update(acc.pitch, g.y, dt);
    const float z = medianKalman_.update(tilt::fromAxes(x, y).tilt, periods);
    const float average = medianAverage_.update(z);
    if (medianAverage_.ready()) frame.stages[MedianHybrid] = {x, y, average};
    return;
  }

  frame.temperatureApplied = temperature_.apply(temperatureC, gyroBiasTemperatureC, a, g);
  const Angles acc = frame.temperatureApplied ? tilt::fromGravity(a) : Angles{};
  if (!upright(acc)) {
    resetExperiments();
    return;
  }
  const float x = temperatureRoll_.update(acc.roll, g.x, dt);
  const float y = temperaturePitch_.update(acc.pitch, g.y, dt);
  const float z = temperatureKalman_.update(tilt::fromAxes(x, y).tilt, periods);
  const float average = temperatureAverage_.update(z);
  if (temperatureAverage_.ready()) frame.stages[TemperatureHybrid] = {x, y, average};
}

InclinationFrame InclinationPipeline::update(const Sample& s, const CalibrationData& c,
                                            Stage experiment) {
  InclinationFrame output;
  output.baselineSet = baselineSet_;
  if (experiment != lastExperiment_) {
    resetExperiments();
    lastExperiment_ = experiment;
  }
  if (s.status != SampleStatus::Valid) {
    if (haveSample_) resetWindows();
    if (lastExperimentalUs_) resetExperiments();
    return output;
  }

  const int64_t elapsed = haveSample_ ? s.timeUs - lastUs_ : config::kSampleIntervalUs;
  if (haveSample_ && (elapsed <= 0 || s.sequence == lastSequence_)) {
    output.gap = true;
    return output;
  }
  if (haveSample_ && (s.sequence - lastSequence_ != 1 ||
                      elapsed > 3 * config::kSampleIntervalUs / 2)) {
    output.gap = true;
    resetWindows();
    resetExperiments();
  }
  if (elapsed > config::kMaxFusionGapUs) reset();
  const float dt = static_cast<float>(elapsed) * 1e-6f;
  lastUs_ = s.timeUs;
  lastSequence_ = s.sequence;
  haveSample_ = true;

  const Vec3 a = c.accel.apply(s.accelerationG);
  output.stages[Raw] = tilt::fromGravity(s.accelerationG);
  const Angles acc = output.stages[Calibrated] = tilt::fromGravity(a);
  output.dynamic = !plausible(a);
  output.unsuitablePose = !output.dynamic && !upright(acc);
  const bool trustworthy = !output.dynamic && !output.unsuitablePose;
  const int64_t timeSinceTrusted = lastStationaryUs_ ? s.timeUs - lastStationaryUs_ : 0;
  if (timeSinceTrusted > config::kMaxFusionGapUs) {
    roll_.reset();
    pitch_.reset();
    paperX_.reset();
    paperY_.reset();
    standalone_.reset();
    hybrid_.reset();
    paper_.reset();
    resetWindows();
  }
  const float kalmanPeriods = (timeSinceTrusted ? timeSinceTrusted : config::kSampleIntervalUs) /
                              static_cast<float>(config::kSampleIntervalUs);
  if (trustworthy) {
    output.stages[StandaloneKalman] = {acc.roll, acc.pitch,
                                       standalone_.update(acc.tilt, kalmanPeriods)};
    lastStationaryUs_ = s.timeUs;
  }

  const Vec3 gyro{s.gyroDps.x - c.gyroBiasDps.x, s.gyroDps.y - c.gyroBiasDps.y,
                  s.gyroDps.z - c.gyroBiasDps.z};
  if (!c.gyroConfirmed || !finite(gyro) || output.unsuitablePose) {
    roll_.reset();
    pitch_.reset();
    paperX_.reset();
    paperY_.reset();
    hybrid_.reset();
    paper_.reset();
    resetWindows();
    resetExperiments();
    return output;
  }

  // A short gap provides a gravity observation but no reliable integral for the missing frame.
  const float gyroDt = output.gap ? 0.0f : dt;
  const float x = roll_.update(trustworthy ? acc.roll : NAN, gyro.x, gyroDt);
  const float y = pitch_.update(trustworthy ? acc.pitch : NAN, gyro.y, gyroDt);
  const Angles fused = tilt::fromAxes(x, y);
  if (!upright(fused)) {
    roll_.reset();
    pitch_.reset();
    paperX_.reset();
    paperY_.reset();
    resetWindows();
    resetExperiments();
    return output;
  }
  const Angles paperAcc = trustworthy ? tilt::paperAxes(a) : Angles{};
  // Preserve the manuscript's X/Y accelerometer and gyro pairings for comparison.
  const float px = paperX_.update(paperAcc.roll, gyro.x, gyroDt);
  const float py = paperY_.update(paperAcc.pitch, gyro.y, gyroDt);
  output.stages[Complementary] = fused;
  if (!trustworthy) {
    output.gyroPrediction = true;
    resetWindows();
    resetExperiments();
    return output;
  }

  const float z = hybrid_.update(fused.tilt, kalmanPeriods);
  output.stages[Hybrid] = {x, y, z};
  const Angles averaged{xAverage_.update(x), yAverage_.update(y), zAverage_.update(z)};
  const Angles approximate{paperXAverage_.update(px), paperYAverage_.update(py),
                           paperAverage_.update(paper_.update(hypotf(px, py), kalmanPeriods))};
  output.ready = zAverage_.ready();
  if (output.ready) {
    output.stages[Final] = averaged;
    output.stages[PaperApproximation] = approximate;
  }
  updateExperiments(experiment, dt, kalmanPeriods, a, gyro, s.temperatureC,
                    c.gyroBiasTemperatureC, output);
  if (experiment == MedianHybrid || experiment == TemperatureHybrid) lastExperimentalUs_ = s.timeUs;

  if (output.ready && baselineSet_) {
    output.relative = {tilt::wrap180(averaged.roll - baselineAngles_.roll),
                       averaged.pitch - baselineAngles_.pitch,
                       tilt::separation(baselineGravity_, tilt::gravityVector(averaged))};
    const float threshold = settings_.thresholdDeg;
    output.alertReady = isfinite(threshold) && threshold > 0;
    if (output.alertReady) {
      if (fabsf(output.relative.roll) >= threshold) output.alertAxes |= 1;
      if (fabsf(output.relative.pitch) >= threshold) output.alertAxes |= 2;
      if (fabsf(averaged.tilt - baselineAngles_.tilt) >= threshold) output.alertAxes |= 4;
    }
  }
  return output;
}

} // namespace imu
