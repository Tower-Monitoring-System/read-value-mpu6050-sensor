#include "InclinationPipeline/InclinationPipeline.h"
#include "MonitorRuntime/ReferenceCapture.h"
#include "TiltCalculator/TiltCalculator.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <fstream>
#include <stdexcept>
#include <string>

namespace {
using namespace imu;

void near(double measured, double expected, double tolerance = 1e-5) {
  if (!std::isfinite(measured) || std::abs(measured - expected) > tolerance) {
    std::fprintf(stderr, "expected %.9g +/- %.9g, got %.9g\n", expected, tolerance, measured);
    std::abort();
  }
}

Sample sample(unsigned seq, float roll = 0, float pitch = 0, Vec3 gyro = {}) {
  Sample s;
  s.timeUs = int64_t(seq) * config::kSampleIntervalUs;
  s.sequence = seq;
  s.status = SampleStatus::Valid;
  s.accelerationG = tilt::gravityVector({roll, pitch, NAN});
  s.gyroDps = gyro;
  s.temperatureC = 25;
  return s;
}

CalibrationData calibrated() {
  CalibrationData c;
  c.gyroConfirmed = true;
  c.gyroBiasTemperatureC = 25;
  return c;
}

void geometry() {
  for (Angles a : {Angles{0.10f, -0.20f, NAN}, Angles{30, -20, NAN}, Angles{-75, 75, NAN}}) {
    const Vec3 g = tilt::gravityVector(a);
    const Angles b = tilt::fromGravity(g);
    near(b.roll, a.roll, 1e-4);
    near(b.pitch, a.pitch, 1e-4);
    near(b.tilt, tilt::separation({0, 0, 1}, g), 1e-4);
  }
  near(tilt::fromGravity({0, 0, -1}).tilt, 180);
  assert(std::isnan(tilt::fromGravity({0, 0, 0}).tilt));
  assert(std::isnan(tilt::fromGravity({-1, 0, 0}).roll));
  near(tilt::fromAxes(0.001f, 0).tilt, 0.001, 1e-7);
  const Angles paper = tilt::paperAxes(tilt::gravityVector({22, 33, NAN}));
  near(paper.roll, -33);
  near(paper.pitch, asin(sin(22 / 57.295779513) * cos(33 / 57.295779513)) * 57.295779513, 2e-5);
  near(tilt::separation(tilt::gravityVector({30, 10, NAN}),
                        tilt::gravityVector({30.1f, 10, NAN})), 0.098481, 2e-5);
}

void individualFilters() {
  ComplementaryFilter c(0.98f);
  const auto direction = [](float roll) { return tilt::gravityVector({roll, 0, NAN}); };
  const auto angle = [](Vec3 g) { return tilt::fromGravity(g).roll; };
  assert(!tilt::hasDirection(c.update({}, {20, 0, 0}, 0.02f)));
  near(angle(c.update(direction(11), {20, 0, 0}, 0.5f)), 11);
  near(angle(c.update(direction(12), {2, 0, 0}, 0.025f)), 0.98 * 11.05 + 0.02 * 12, 0.00002);
  near(angle(c.update({}, {-2, 0, 0}, 0.25f)), 0.98 * 11.05 + 0.02 * 12 - 0.5, 0.00002);
  assert(!c.configure(NAN));
  c.reset();
  near(angle(c.update(direction(179), {}, 0)), 179, 0.00003);
  assert(angle(c.update(direction(-179), {}, 0.02f)) > 179);

  KalmanFilter k({0.001f, 0.03f});
  near(angle(k.update(direction(2))), 2);
  const double gain = 0.032 / 0.062;
  near(angle(k.update(direction(3), 2)), 2 + gain);
  near(k.gain(), gain);
  near(k.covariance(), 0.03 * gain);
  assert(!tilt::hasDirection(k.update({NAN, 0, 0})));
  assert(!tilt::hasDirection(k.update(direction(12), 0)));
  assert(!tilt::hasDirection(k.update(direction(12), INFINITY)));
  near(k.covariance(), 0.03 * gain);
  assert(!k.configure({-1, 0}));
  k.reset();
  near(angle(k.update(direction(0.35f))), 0.35);
  const float largest = std::numeric_limits<float>::max();
  assert(k.configure({largest, 0.03f}));
  near(angle(k.update(direction(83))), 83);
  near(angle(k.update(direction(0.35f), largest)), 0.35);
  near(k.covariance(), 0.03);

  MovingAverageFilter average(3);
  assert(!tilt::hasDirection(average.update({1, -2, 3})));
  assert(!tilt::hasDirection(average.update({NAN, 0, 0})));
  assert(!tilt::hasDirection(average.update({2, -4, 6})));
  assert(!average.ready());
  for (unsigned i = 3; i <= 20; ++i) {
    const float value = float(i);
    const auto mean = average.update({value, -2 * value, 3 * value});
    assert(average.ready());
    near(mean.x, i - 1);
    near(mean.y, -2.0 * (i - 1));
    near(mean.z, 3.0 * (i - 1));
  }
  average.reset();
  assert(!tilt::hasDirection(average.update({301, 0, 0})));
  assert(!average.ready());

}

void statistics() {
  SignalStatistics stats;
  assert(std::isnan(stats.mean()) && std::isnan(stats.rmse()));
  stats.add(1, 0, 2);
  stats.add(2, 1, 2);
  stats.add(3, 2, 2);
  stats.add(NAN);
  near(stats.mean(), 2);
  near(stats.standardDeviation(), 1);
  near(stats.min(), 1);
  near(stats.max(), 3);
  near(stats.peakToPeak(), 2);
  near(stats.rms(), sqrt(14.0 / 3));
  near(stats.mae(), 2.0 / 3);
  near(stats.rmse(), sqrt(2.0 / 3));
  near(stats.meanError(), 0);
  near(stats.maxAbsoluteError(), 1);
  near(stats.driftPerHour(), 3600);
  assert(stats.referenceCount() == 3 && stats.count() == 3);
  JitterHistogram histogram;
  for (uint32_t i = 0; i < 99; ++i) histogram.add(120);
  histogram.add(75000);
  assert(histogram.percentile(95) == 199 && histogram.percentile(99) == 199);
  assert(histogram.percentile(100) == 75000);

}

void calibration() {
  SensorCalibration c;
  c.start(0);
  const Vec3 bias{0.15f, -0.23f, 0.01f};
  for (unsigned i = 1; i <= 100; ++i) {
    const float motion = i < 70 ? 0 : (i % 2 ? 0.85f : -0.85f);
    c.update(sample(i, 24 + motion, 16, bias));
  }
  assert(c.collected() == 0);
  assert(c.diagnostics().last == CalibrationIssue::AccelNoise);
  for (unsigned i = 101; i < 101 + config::kCalibrationSamples; ++i) {
    const bool done = c.update(sample(i, 24, 16, bias));
    assert(done == (i == 100 + config::kCalibrationSamples));
  }
  assert(c.data().gyroConfirmed && !c.data().accelConfirmed);
  near(c.data().gyroBiasDps.x, bias.x);
  near(c.data().gyroBiasDps.y, bias.y);
  near(c.data().gyroBiasDps.z, bias.z);
  near(c.data().gyroBiasTemperatureC, 25);
  near(tilt::fromGravity(c.data().accel.apply(sample(1, 24, 16).accelerationG)).roll, 24);

  assert(c.setAccelerometer({{0.01f, 0.02f, -0.03f}, {1.01f, 0.99f, 1.02f}}));
  assert(!c.setAccelerometer({{0, 0, 0}, {0, 1, 1}}));
  const CalibrationData saved = c.data();
  SensorCalibration rebooted;
  assert(rebooted.load(saved) && rebooted.data().accelConfirmed && !rebooted.data().gyroConfirmed);
  assert(rebooted.storedGyroAvailable() && rebooted.forStorage().gyroConfirmed);
  rebooted.start(10000);
  rebooted.update(sample(1));
  rebooted.update(sample(3));
  assert(rebooted.collected() == 2);
  Sample invalid = sample(4);
  invalid.status = SampleStatus::I2cError;
  rebooted.update(invalid);
  assert(rebooted.collected() == 2);
  invalid.timeUs = config::kSampleIntervalUs + config::kCalibrationTimeoutUs;
  rebooted.update(invalid);
  assert(rebooted.state() == CalibrationState::Timeout);
  assert(rebooted.diagnostics().last == CalibrationIssue::I2c);
  assert(rebooted.diagnostics().events[unsigned(CalibrationIssue::Timeout)] == 1);

  rebooted.start(0);
  rebooted.update(sample(1));
  auto moved = sample(2, 0, 0, {8, 0, 0});
  rebooted.update(moved);
  assert(rebooted.diagnostics().last == CalibrationIssue::Motion && rebooted.collected() == 0);
  auto gravity = sample(3);
  gravity.accelerationG.z = 0.6f;
  rebooted.update(gravity);
  assert(rebooted.diagnostics().last == CalibrationIssue::Gravity);
  for (unsigned i = 4; i < 54; ++i)
    rebooted.update(sample(i, 0, 0, {i % 2 ? 0.3f : -0.3f, 0, 0}));
  assert(rebooted.diagnostics().last == CalibrationIssue::GyroNoise && rebooted.collected() == 0);
  rebooted.update(sample(54));
  rebooted.update(sample(70, 0, 0, {12, -17, 6}), 16);
  assert(rebooted.collected() == 1);
  for (unsigned i = 71; i < 71 + config::kCalibrationSamples - 1; ++i)
    rebooted.update(sample(i, 0, 0, {12, -17, 6}));
  assert(rebooted.data().gyroConfirmed);
  SensorCalibration level;
  assert(level.startLevel(0, {0, 0, 1}));
  for (unsigned i = 1; i <= config::kCalibrationSamples; ++i) {
    auto lev = sample(i);
    lev.accelerationG = {0.02f, -0.015f, 1.01f};
    level.update(lev);
  }
  assert(level.data().accelConfirmed);
  near(level.data().accel.offsetG.x, 0.02);
  near(level.data().accel.offsetG.y, -0.015);
  near(level.data().accel.offsetG.z, 0.01);
  near(level.data().accel.scale.z, 1);
}

void pipelineValidityAndBaseline() {
  InclinationPipeline p;
  CalibrationData c;
  auto frame = p.update(sample(1, 8, 0, {5, 0, 0}), c);
  assert(std::isnan(frame.stages[Complementary].roll));
  assert(frame.states[Complementary] == StageState::WaitingForGyro);
  assert(frame.states[Raw] == StageState::Ready && frame.states[StandaloneKalman] == StageState::Ready);
  near(frame.stages[Calibrated].roll, 8);
  for (unsigned i = 2; i <= 15; ++i) frame = p.update(sample(i, 8, 0, {5, 0, 0}), c, MovingAverage);
  assert(frame.states[MovingAverage] == StageState::Ready && !frame.ready);
  near(frame.stages[MovingAverage].roll, 8);
  assert(p.setBaseline(frame, MovingAverage, true));
  for (unsigned i = 16; i < 16 + config::kBaselineCaptureSamples; ++i)
    frame = p.update(sample(i, 8, 0, {5, 0, 0}), c, Calibrated);
  near(frame.relative.tilt, 0);
  assert(p.baseline().valid == kAccelStages);
  assert(frame.baselineFallback && frame.baselineSource == MovingAverage);
  p.clearBaseline();
  p.reset();
  c.gyroConfirmed = true;
  for (unsigned i = 2; i <= 18; ++i) {
    frame = p.update(sample(i, 1, 0), c);
    assert(frame.ready == (i >= 11));
  }
  near(frame.stages[Final].tilt, 1);
  assert(p.setBaseline(frame));
  frame = p.update(sample(19, 1, 0), c);
  assert(!frame.baselineSet); // The first frame cannot commit a 250-sample baseline.
  for (unsigned i = 20; i < 19 + config::kBaselineCaptureSamples; ++i)
    frame = p.update(sample(i, 1, 0), c);
  assert(p.baseline().valid == kAllStages);
  near(frame.relative.tilt, 0);
  near(frame.stages[Final].tilt, 1);
  assert(frame.alertReady && !frame.alertAxes);
  for (unsigned i = 19 + config::kBaselineCaptureSamples; i < 800; ++i) frame = p.update(sample(i, 0, 1), c);
  near(frame.stages[Final].tilt, 1, 0.002);
  near(frame.relative.tilt, 1.41418, 0.002);
  assert(frame.alertAxes == 7); // Equal absolute Z can still represent significant relative Z.

  Sample invalid = sample(800);
  invalid.status = SampleStatus::I2cError;
  frame = p.update(invalid, c);
  assert(!frame.ready && !frame.alertReady && std::isnan(frame.stages[Raw].roll));
  frame = p.update(sample(801, 0, 1, {200, 0, 0}), c);
  assert(frame.gap && !frame.ready && !frame.alertReady);
  assert(frame.states[Final] == StageState::Ready);
  near(frame.stages[Complementary].roll, 0, 0.001);
  frame = p.update(sample(810, 0.25f, 0, {200, 0, 0}), c);
  assert(frame.gap && !frame.ready && frame.baselineSet);
  near(frame.stages[Complementary].roll, 0.25);
  near(frame.stages[StandaloneKalman].roll, 0.25);
  near(frame.stages[Hybrid].roll, 0.25);
  frame = p.update(sample(810, 1, 1), c);
  assert(frame.gap && std::isnan(frame.stages[Complementary].roll));
  Sample dynamic = sample(811, 0.25f);
  dynamic.accelerationG.z += 0.4f;
  frame = p.update(dynamic, c);
  assert(frame.dynamic && !frame.gyroPrediction && !frame.ready && !frame.alertReady);
  frame = p.update(sample(812, 100, 0), c);
  assert(frame.states[Hybrid] == StageState::Ready && !frame.ready);
  near(frame.stages[Raw].tilt, 100, 0.00005);
  auto clipped = sample(813, 0, 0, {250, 0, 0});
  clipped.status = SampleStatus::GyroSaturated;
  frame = p.update(clipped, c);
  assert(frame.states[Raw] == StageState::Ready && frame.states[StandaloneKalman] == StageState::Ready);
  assert(frame.states[Complementary] == StageState::InvalidGyro);

  FilterSettings settings;
  settings.alpha = 0.95f;
  settings.window = 3;
  assert(p.configure(settings));
  for (unsigned i = 814; i < 817; ++i) frame = p.update(sample(i, 1, 0), c);
  assert(frame.ready && frame.baselineStages == (kAccelStages & ~stageBit(MovingAverage)));
  settings.hybrid.r = NAN;
  assert(!p.configure(settings));
}

void nodeFusionContinuity() {
  InclinationPipeline pipeline;
  const auto calibration = calibrated();
  unsigned sequence = 1;
  const auto tick = [&](float roll, Vec3 rate = {}) {
    return pipeline.update(sample(sequence++, roll, 0, rate), calibration);
  };

  for (unsigned i = 0; i < 80; ++i) {
    const auto frame = tick(2, {0.4f, 0, 0});
    near(tilt::separation(frame.gravity[Complementary], frame.gravity[Calibrated]), 0);
  }
  auto frame = tick(2, {4, 0, 0});
  frame = tick(2, {4, 0, 0});
  assert(tilt::separation(frame.gravity[Complementary], frame.gravity[Calibrated]) > 0.05f);
  auto dynamic = sample(sequence++, 2, 0, {4, 0, 0});
  dynamic.accelerationG.z += 0.4f;
  frame = pipeline.update(dynamic, calibration);
  assert(frame.gyroPrediction && !frame.ready && !frame.alertReady);
  frame = tick(2, {4, 0, 0});
  near(tilt::separation(frame.gravity[Complementary], frame.gravity[Calibrated]), 0);
  for (unsigned i = 0; i < config::kMovingAverageSize; ++i) frame = tick(2, {0.4f, 0, 0});
  near(tilt::separation(frame.gravity[Complementary], frame.gravity[Calibrated]), 0);
  assert(frame.ready);

  auto lost = sample(sequence++);
  lost.status = SampleStatus::I2cError;
  assert(!pipeline.update(lost, calibration).ready);
  frame = tick(2);
  assert(frame.gap && !frame.ready && frame.states[Final] == StageState::Ready);
  assert(tick(2).ready);

  sequence += 3;
  frame = tick(4);
  assert(frame.gap && frame.states[Final] == StageState::WarmingUp);
  for (unsigned i = 1; i < config::kMovingAverageSize; ++i) frame = tick(4);
  assert(frame.ready);
  near(frame.stages[Final].roll, 4);

  sequence += config::kMaxRecoverySlots;
  frame = tick(4);
  assert(frame.gap && frame.states[Final] == StageState::WarmingUp);
}

void vectorKalman() {
  FilterSettings settings;
  settings.window = 2;
  settings.standalone = config::gravityNoiseFromDegrees(0.001f, 0.03f);
  settings.hybrid = config::gravityNoiseFromDegrees(0.004f, 0.01f);
  InclinationPipeline p(settings);
  auto alternate = settings;
  alternate.standalone.q *= 50;
  InclinationPipeline other(alternate);
  alternate.standalone = settings.standalone;
  alternate.hybrid.r *= 50;
  InclinationPipeline differentHybrid(alternate);
  const auto c = calibrated();
  auto first = sample(1, -3, 18);
  first.timeUs = 0;
  const auto before = p.update(first, c, StandaloneKalman);
  other.update(first, c);
  differentHybrid.update(first, c);
  assert(!before.ready && before.states[Final] == StageState::WarmingUp);
  for (Stage stage : {StandaloneKalman, Hybrid}) {
    near(before.stages[stage].roll, -3);
    near(before.stages[stage].pitch, 18);
  }

  auto second = sample(2, -2, 17, {30, -25, 0});
  second.timeUs = first.timeUs + 24000;
  const auto after = p.update(second, c, Hybrid);
  const auto changed = other.update(second, c, StandaloneKalman);
  const auto changedHybrid = differentHybrid.update(second, c);
  const auto angle = [&](Stage stage, const InclinationFrame& f) {
    return tilt::separation(after.gravity[stage], f.gravity[stage]);
  };
  near(angle(Hybrid, changed), 0);
  near(angle(StandaloneKalman, changedHybrid), 0);
  assert(angle(StandaloneKalman, changed) > 0.1f);
  assert(angle(Hybrid, changedHybrid) > 0.03f);
  const auto expectedFraction = [](config::KalmanParameters p) {
    const double prior = p.r + p.q * 1.2;
    return prior / (prior + p.r);
  };
  const Vec3 initial = before.gravity[Calibrated];
  near(tilt::separation(initial, after.gravity[StandaloneKalman]),
       tilt::separation(initial, after.gravity[Calibrated]) * expectedFraction(settings.standalone), 0.00004);
  near(tilt::separation(initial, after.gravity[Hybrid]),
       tilt::separation(initial, after.gravity[Complementary]) * expectedFraction(settings.hybrid), 0.00004);

  assert(after.ready && after.states[Final] == StageState::Ready);
  const auto hybrid = after.gravity[Hybrid];
  near(tilt::separation(after.gravity[Final], {initial.x + hybrid.x, initial.y + hybrid.y, initial.z + hybrid.z}), 0);
  for (Stage stage : {StandaloneKalman, Hybrid, Final}) {
    const auto a = after.stages[stage];
    near(a.tilt, tilt::separation({0, 0, 1}, tilt::gravityVector(a)));
    assert(a.roll < 0 && a.pitch > 0 && a.tilt > 0);
  }
}

void baselineCapture() {
  InclinationPipeline p;
  auto c = calibrated();
  c.accel = {{0.02f, 0, 0}, {1, 1, 1}};
  unsigned sequence = 1;
  const auto tick = [&](float roll, float pitch = 24, Vec3 gyro = {}) {
    return p.update(sample(sequence++, roll, pitch, gyro), c);
  };
  InclinationFrame frame;
  for (unsigned i = 0; i < 30; ++i) frame = tick(-1.5f);
  assert(p.startBaseline(frame, int64_t(sequence - 1) * config::kSampleIntervalUs, Final));
  assert(!p.startBaseline(frame, int64_t(sequence) * config::kSampleIntervalUs, Raw));
  for (unsigned i = 0; i < 40; ++i) frame = tick(-1.5f);
  const auto count = frame.baselineCapture.accepted;
  auto dropped = sample(sequence++);
  dropped.status = SampleStatus::I2cError;
  frame = p.update(dropped, c);
  assert(frame.baselineCapture.accepted == count && !frame.baselineSet);
  unsigned guard = 0;
  while (p.baselineProgress().accepted < config::kBaselineCaptureSamples - 1 && guard++ < 300)
    frame = tick(-1.5f);
  assert(frame.baselineCapture.accepted == 249 && !frame.baselineSet);
  frame = tick(-1.3f);
  assert(frame.baselineCapture.state == BaselineState::Complete && frame.baselineCapture.accepted == 250);
  assert(p.baseline().valid == kAllStages);
  near(p.baseline().angles[Raw].roll, (-1.5 * 249 - 1.3) / 250.0, 2e-5);
  assert(fabs(p.baseline().angles[Raw].pitch - p.baseline().angles[Calibrated].pitch) > 0.9);
  near(magnitude(p.baseline().gravity[Raw]), 1, 1e-6);
  for (unsigned i = 0; i < 120; ++i) frame = tick(-1.5f);
  auto before = p.baseline();
  frame = p.update(sample(sequence++, -1.5f, 24), c, Raw);
  near(frame.relative.roll, -0.0008, 2e-5);
  near(frame.relative.pitch, 0, 1e-5);
  assert(frame.baselineSource == Final && p.baseline().capturedUs == before.capturedUs);

  assert(p.setBaseline(frame, Raw));
  for (unsigned i = 0; i < 30; ++i) frame = tick(-1.5f);
  const auto moved = tick(5, 24, {4, 0, 0});
  assert(moved.baselineCapture.state == BaselineState::WaitingStable && moved.baselineCapture.accepted == 0);
  for (unsigned i = 0; i < unsigned(config::kBaselineCaptureTimeoutMs / 20); ++i) frame = tick(5);
  assert(frame.baselineCapture.state == BaselineState::Timeout);
  assert(p.baseline().capturedUs == before.capturedUs && p.baseline().valid == kAllStages);
  assert(p.setBaseline(frame, Raw));
  for (unsigned i = 0; i < 50; ++i) frame = tick(5);
  assert(p.cancelBaseline() && !p.cancelBaseline());
  assert(p.baseline().capturedUs == before.capturedUs);
  assert(p.setBaseline(frame, Raw));
  for (unsigned i = 0; i < config::kBaselineCaptureSamples; ++i) frame = tick(5);
  assert(p.baseline().source == Raw && p.baseline().capturedUs > before.capturedUs);
  near(p.baseline().angles[Raw].roll, 5);
  p.clearBaseline(kAllStages & ~kAccelStages);
  assert(p.baseline().valid == kAccelStages);
  frame = tick(5);
  assert(isnan(frame.relative.roll));
}

void intermittentCalibrationAndConcurrentStages() {
  SensorCalibration delayed;
  delayed.start(0);
  auto offline = sample(1);
  offline.timeUs = config::kCalibrationTimeoutUs + 1;
  offline.status = SampleStatus::Offline;
  delayed.update(offline);
  assert(delayed.active());
  const Vec3 largeBias{12, -17, 6};
  for (unsigned i = 2; i <= 2140; ++i) {
    auto frame = sample(i, 35, -20, largeBias);
    frame.timeUs += config::kCalibrationTimeoutUs;
    delayed.update(frame);
  }
  assert(delayed.data().gyroConfirmed);
  near(delayed.data().gyroBiasDps.y, -17);

  SensorCalibration calibration;
  calibration.start(0);
  for (unsigned i = 1; i <= 2100; ++i) {
    auto s = sample(i, -1.111f, -1.187f, {0.15f, -0.23f, 0.01f});
    if (i % 217 == 0) s.status = SampleStatus::NotReady;
    calibration.update(s);
  }
  assert(calibration.data().gyroConfirmed);
  near(calibration.data().gyroBiasDps.y, -0.23);
  InclinationPipeline pipeline;
  InclinationFrame frame;
  for (unsigned i = 2101; i <= 2120; ++i)
    frame = pipeline.update(sample(i, 1, 0), calibration.data(), i % 2 ? Final : Raw);
  assert(frame.ready);
  for (const auto state : frame.states) assert(state == StageState::Ready);
  assert(calibration.diagnostics().events[unsigned(CalibrationIssue::Gap)] == 9);
  auto bad = sample(2121);
  bad.status = SampleStatus::Offline;
  frame = pipeline.update(bad, calibration.data());
  assert(!frame.ready && !stageHasData(frame.states[Raw]));
  for (unsigned i = 2300; i < 2310; ++i) frame = pipeline.update(sample(i, 8), calibration.data());
  assert(frame.ready && calibration.data().gyroConfirmed);
}

void referenceCapture() {
  monitor::ReferenceCapture test;
  monitor::ReferenceRecord settings;
  settings.stage = Hybrid;
  settings.gyroConfirmed = true;
  settings.settings = {{1, 2, 9}, 30, false};
  assert(!test.start(settings, 0));
  settings.settings.totalInferred = true;
  assert(test.start(settings, 1000000));
  assert(!test.reset() && !test.start(settings, 1100000));
  InclinationFrame f;
  const float z = tilt::fromAxes(1, 2).tilt;
  f.stages[Hybrid] = {2, 4, z + 0.5f};
  for (unsigned i = 0; i < StageCount; ++i) {
    f.states[i] = StageState::Ready;
    f.stages[i] = f.stages[Hybrid];
  }
  test.update(f, 5999999);
  assert(!test.axis(0).count);
  test.update(f, 6000000);
  f.stages[Hybrid] = {-1, -2, z + 1.5f};
  test.update(f, 6020000);
  f.states[Hybrid] = StageState::WarmingUp;
  test.update(f, 6040000);
  f.states[Hybrid] = StageState::Ready;
  f.dynamic = true;
  test.update(f, 6060000);
  assert(test.axis(0).count == 2 && test.record().observed == 4);
  for (unsigned i = 0; i < StageCount; ++i) assert(test.axis(static_cast<Stage>(i), 0).count == 2);
  near(test.axis(Raw, 0).meanError, 1);
  near(test.axis(0).meanError, -0.5);
  near(test.axis(0).maxError, 2);
  near(test.axis(0).mae, 1.5);
  near(test.axis(0).rmse, sqrt(2.5));
  near(test.axis(1).mae, 3);
  near(test.axis(1).rmse, sqrt(10.0));
  near(test.axis(2).mae, 1);
  near(test.axis(2).rmse, sqrt(1.25));
  near(test.axis(2).peakToPeak, 1);
  test.update(f, 36000000);
  assert(test.record().state == monitor::ReferenceState::Complete && test.axis(2).count == 2);
  assert(test.reset() && std::isnan(test.axis(2).mae));
  settings.stage = MovingAverage;
  settings.gyroConfirmed = false;
  settings.settings = {{}, 60, false, false};
  assert(test.start(settings, 37000000));
  f.dynamic = false;
  f.states[Hybrid] = StageState::WaitingForGyro;
  test.update(f, 42000000);
  assert(test.axis(Hybrid, 0).count == 0 && test.axis(MovingAverage, 0).count == 1);
  assert(isnan(test.axis(0).mae) && isnan(test.axis(0).maxError));
  assert(test.stop(42100000) && test.record().endUs == 42100000);
  settings.settings = {{NAN, 3, NAN}, 30, true, true};
  assert(test.start(settings, 43000000));
  test.update(f, 48000000);
  assert(test.axis(0).count == 1 && isnan(test.axis(0).mae));
  near(test.axis(1).mae, 1);
  assert(isnan(test.axis(2).mae) && !test.record().settings.totalInferred);

}

void relativeAccuracy() {
  using namespace monitor;
  ReferenceCapture test;
  ReferenceRecord record;
  record.gyroConfirmed = true;
  record.settings = {{0.5f, 0, NAN}, 30, true, true, AccuracyMode::Relative};
  assert(!test.start(record, 0));
  record.baseline.valid = kAllStages;
  record.baseline.capturedUs = 120;
  InclinationFrame frame;
  for (unsigned i = 0; i < StageCount; ++i) {
    // Stage-specific offsets should cancel only against the matching baseline.
    const float angle = -1.5f - i * 0.1f;
    record.baseline.angles[i] = tilt::fromAxes(angle, 25);
    record.baseline.gravity[i] = tilt::gravityVector(record.baseline.angles[i]);
    frame.stages[i] = tilt::fromAxes(angle + 0.51f, 25);
    frame.gravity[i] = tilt::gravityVector(frame.stages[i]);
    frame.states[i] = StageState::Ready;
  }
  record.stage = Raw;
  record.settings.mode = AccuracyMode::Auto;
  assert(test.start(record, 1000000) && test.record().settings.mode == AccuracyMode::Relative);
  assert(isnan(test.record().settings.angles.tilt));
  test.update(frame, 5999999);
  assert(test.axis(0).count == 0);
  test.update(frame, 6000000);
  test.update(frame, 6000000);
  near(frame.stages[Raw].roll, -0.990, 2e-6);
  near(record.baseline.relative(Raw, frame.stages[Raw], frame.gravity[Raw]).roll, 0.510, 2e-6);
  for (unsigned i = 0; i < StageCount; ++i) {
    const auto roll = test.axis(static_cast<Stage>(i), 0);
    assert(roll.count == 1);
    near(roll.mae, 0.010, 2e-6);
    near(roll.rmse, 0.010, 2e-6);
    near(roll.maxError, 0.010, 2e-6);
    near(roll.meanError, 0.010, 2e-6);
  }
  assert(isnan(test.axis(2).mae));
  const double d = 57.29577951308232;
  const double expected = acos(pow(sin(25 / d), 2) + pow(cos(25 / d), 2) * cos(0.51 / d)) * d;
  near(test.axis(2).mean, expected, 2e-6);
  assert(test.stop(6010000));
  record.settings.mode = AccuracyMode::Absolute;
  assert(test.start(record, 6100000));
  test.update(frame, 11100000);
  near(test.axis(0).mae, 1.49, 2e-6);
  assert(test.stop(11110000));

  record.settings.mode = AccuracyMode::Relative;
  record.settings.totalInferred = false;
  record.settings.angles.tilt = 0.2f; // An independent relative reference, without independent starting geometry.
  assert(test.start(record, 11200000));
  test.update(frame, 16200000);
  near(test.axis(2).mae, expected - 0.2, 2e-6);
  assert(test.stop(16210000));

  record.settings.angles.tilt = NAN;
  record.settings.totalInferred = true;
  record.settings.independentOrigin = {-2, 25, NAN};
  assert(test.start(record, 16300000));
  const double referenceZ = acos(pow(sin(25 / d), 2) + pow(cos(25 / d), 2) * cos(0.5 / d)) * d;
  near(test.record().settings.angles.tilt, referenceZ, 2e-6);
  test.update(frame, 21300000);
  near(test.axis(2).mae, expected - referenceZ, 2e-6);
  assert(test.stop(21310000));
  record.baseline.valid = kAccelStages & ~stageBit(Raw);
  assert(!test.start(record, 21400000)); // Relative never becomes absolute because this stage lacks a baseline.
  record.stage = Calibrated;
  assert(test.start(record, 21500000));
  frame.states[Hybrid] = StageState::WaitingForGyro;
  test.update(frame, 26500000);
  assert(test.axis(Calibrated, 0).count == 1 && test.axis(Hybrid, 0).count == 0);
}

void filteredRelativeAccuracy() {
  using namespace monitor;
  constexpr float startX = -1.5f, startY = 25.0f, deltaX = 0.5f, deltaY = -0.35f;
  constexpr double rad = 3.14159265358979323846 / 180.0;
  constexpr float x = startX + deltaX, y = startY + deltaY;
  const double truthZ = acos(sin(startY * rad) * sin(y * rad) +
                             cos(startY * rad) * cos(y * rad) * cos(deltaX * rad)) / rad;
  auto c = calibrated();
  c.gyroBiasDps = {12, -17, 6};

  for (Stage selected : {StandaloneKalman, Hybrid, Final}) {
    InclinationPipeline p;
    unsigned n = 1;
    const auto tick = [&](float roll, float pitch) {
      return p.update(sample(n++, roll, pitch, c.gyroBiasDps), c, selected);
    };
    InclinationFrame frame;
    for (unsigned i = 0; i < 20; ++i) frame = tick(startX, startY);
    assert(p.setBaseline(frame, selected));
    for (unsigned i = 0; i < config::kBaselineCaptureSamples; ++i) frame = tick(startX, startY);
    assert(frame.baselineStages == kAllStages);

    ReferenceRecord record;
    record.baseline = p.baseline();
    record.stage = selected;
    record.gyroConfirmed = true;
    record.settings = {{deltaX, deltaY, float(truthZ)}, 30, false, true, AccuracyMode::Relative};
    ReferenceCapture capture;
    const int64_t startedUs = int64_t(n - 1) * config::kSampleIntervalUs;
    assert(capture.start(record, startedUs));
    while (int64_t(n) * config::kSampleIntervalUs < startedUs + kReferenceSettleUs) tick(startX, startY);
    // Body-frame rates yield the intended Euler step at the initial orientation, with bias added.
    const float pRate = deltaX * config::kSampleRateHz;
    const float qRate = deltaY * config::kSampleRateHz;
    const Vec3 stepGyro{c.gyroBiasDps.x + pRate,
                        c.gyroBiasDps.y + qRate * float(cos(startX * rad)),
                        c.gyroBiasDps.z - qRate * float(sin(startX * rad))};
    frame = p.update(sample(n, x, y, stepGyro), c, selected);
    capture.update(frame, int64_t(n++) * config::kSampleIntervalUs);
    const auto baseline = p.baseline().angles[selected];
    const auto actual = frame.stages[selected];
    const double orientationDot = sin(baseline.pitch * rad) * sin(actual.pitch * rad) +
        cos(baseline.pitch * rad) * cos(actual.pitch * rad) * cos((actual.roll - baseline.roll) * rad);
    near(frame.relative.tilt, acos(orientationDot) / rad, 1e-5);
    near(frame.relative.roll, actual.roll - baseline.roll);
    near(frame.relative.pitch, actual.pitch - baseline.pitch);
    assert(frame.relative.roll > 0 && frame.relative.pitch < 0);
    assert(frame.relative.tilt > 0 && frame.relative.tilt < truthZ * 0.3);
    near(capture.axis(selected, 2).mean, frame.relative.tilt);
    near(capture.axis(selected, 2).mae, truthZ - frame.relative.tilt);
    assert(capture.record().observed == 1);

    for (unsigned i = 0; i < 120; ++i) frame = tick(x, y);
    near(frame.relative.roll, deltaX, 0.0002);
    near(frame.relative.pitch, deltaY, 0.0002);
    near(frame.relative.tilt, truthZ, 0.0002);

    // Reconfigure one branch without discarding unrelated baseline orientations or histories.
    FilterSettings settings;
    settings.hybrid.q *= 2;
    assert(p.configure(settings));
    assert(p.baseline().valid == (kAllStages & ~(stageBit(Hybrid) | stageBit(Final))));
    frame = tick(x, y);
    assert(frame.states[MovingAverage] == StageState::Ready && frame.states[Final] == StageState::WarmingUp);
    assert(frame.states[Hybrid] == StageState::Ready);
    near(frame.stages[Hybrid].pitch, frame.stages[Complementary].pitch);
    settings.standalone.r *= 2;
    assert(p.configure(settings));
    assert(!p.baseline().has(StandaloneKalman) && p.baseline().has(Complementary));
  }
}

void fullRangeOrientation() {
  constexpr double rad = 3.14159265358979323846 / 180.0;
  const auto c = calibrated();
  for (float roll : {0.0f, -45.0f, 45.0f, -90.0f, 90.0f, -135.0f, 135.0f, 180.0f}) {
    for (float pitch : {0.0f, -45.0f, 45.0f, -80.0f, 80.0f, -89.0f, 89.0f, -90.0f, 90.0f}) {
      InclinationPipeline p;
      InclinationFrame f;
      for (unsigned n = 1; n <= 30; ++n) f = p.update(sample(n, roll, pitch), c);
      const bool pole = fabsf(pitch) == 90;
      const double z = acos(cos(roll * rad) * cos(pitch * rad)) / rad;
      assert(f.ready && f.usable(Final));
      for (unsigned stage = 0; stage < StageCount; ++stage) {
        assert(f.states[stage] == (pole ? StageState::Partial : StageState::Ready));
        if (pole) assert(isnan(f.stages[stage].roll));
        else near(tilt::wrap180(f.stages[stage].roll - roll), 0, 0.00005);
        near(f.stages[stage].pitch, pitch, 0.00005);
        near(f.stages[stage].tilt, z, 0.00005);
        near(magnitude(f.gravity[stage]), 1, 1e-6);
      }
    }
  }

  // Correct sensor-to-structure mappings can turn several fixed sensor mountings into level.
  unsigned permutations = 0;
  for (int8_t x = -3; x <= 3; ++x)
    for (int8_t y = -3; y <= 3; ++y)
      for (int8_t z = -3; z <= 3; ++z)
        permutations += tilt::Mounting{x, y, z}.valid();
  assert(permutations == 24);
  for (const tilt::Mounting mounting : {tilt::Mounting{1, 2, 3}, {-3, 2, 1}, {1, -3, 2}, {1, -2, -3}}) {
    FilterSettings settings;
    settings.mounting = mounting;
    InclinationPipeline p(settings);
    auto calibratedSensor = c;
    calibratedSensor.accel.offsetG = {0.03f, 0.02f, 0.01f};
    auto s = sample(1);
    const auto sensorVertical = mounting.verticalInSensorFrame();
    s.accelerationG = {sensorVertical.x + 0.03f, sensorVertical.y + 0.02f, sensorVertical.z + 0.01f};
    InclinationFrame f;
    for (unsigned n = 1; n <= 20; ++n) {
      s.sequence = n;
      s.timeUs = sample(n).timeUs;
      f = p.update(s, calibratedSensor);
    }
    near(f.stages[Final].tilt, 0);
    assert(f.stages[Raw].tilt > 0.5f);
    if (mounting.z == 1) {
      // With {-3,2,1}, a positive structural X rate comes from negative sensor Z.
      auto body = tilt::gravityVector({2, 0, NAN});
      s = sample(21, 0, 0, {0, 0, -100});
      s.accelerationG = {body.z + 0.03f, body.y + 0.02f, -body.x + 0.01f};
      f = p.update(s, calibratedSensor);
      near(f.stages[Complementary].roll, 2, 0.00003);
    }
  }

  for (bool crossPitch : {false, true}) {
    InclinationPipeline p;
    const auto input = [crossPitch](unsigned n, float angle, float rate = 0) {
      return crossPitch ? sample(n, 0, angle, {0, rate, 0}) : sample(n, angle, 0, {rate, 0, 0});
    };
    const float initial = crossPitch ? 80 : 170;
    InclinationFrame f;
    for (unsigned n = 1; n <= 30; ++n) f = p.update(input(n, initial), c);
    for (unsigned i = 1; i <= 12; ++i) {
      const auto prior = f;
      f = p.update(input(30 + i, initial + i * 2, 100), c, static_cast<Stage>(i % StageCount));
      assert(f.ready);
      near(f.stages[Complementary].tilt, crossPitch ? initial + i * 2
                               : 180 - fabsf(180 - (initial + i * 2)), 0.0001);
      for (unsigned stage = 0; stage < StageCount; ++stage)
        assert(tilt::separation(prior.gravity[stage], f.gravity[stage]) <= 2.0002f);
      if (crossPitch && i == 5) {
        assert(f.states[Complementary] == StageState::Partial);
        assert(isnan(f.stages[Complementary].roll));
      }
    }
  }
  const Vec3 north{0, 0, 1}, south{0, 0, -1};
  near(tilt::separation(north, south), 180);
  near(tilt::separation(north, tilt::blendDirections(north, south, 0.5f)), 90);
  FilterSettings settings;
  settings.window = 2;
  InclinationPipeline p(settings);
  p.update(sample(1), c);
  const auto cancelling = p.update(sample(2, 180), c);
  assert(cancelling.states[MovingAverage] == StageState::WarmingUp);
  assert(isnan(cancelling.stages[MovingAverage].tilt));
}

void singularBaselineAndAccuracy() {
  using namespace monitor;
  const auto c = calibrated();
  for (float sign : {-1.0f, 1.0f}) {
    InclinationPipeline p;
    InclinationFrame f;
    unsigned n = 1;
    const auto tick = [&](float pitch, Stage selected = Final) {
      return p.update(sample(n++, 0, sign * pitch), c, selected);
    };
    for (unsigned i = 0; i < 20; ++i) f = tick(90);
    assert(p.setBaseline(f, Final));
    for (unsigned i = 0; i < config::kBaselineCaptureSamples; ++i) f = tick(90);
    assert(p.baseline().valid == kAllStages && f.baselineCapture.state == BaselineState::Complete);
    assert(isnan(p.baseline().angles[Final].roll) && isnan(f.relative.roll));
    near(f.relative.tilt, 0);
    near(f.stages[Final].tilt, 90);

    ReferenceRecord record;
    record.stage = Final;
    record.gyroConfirmed = true;
    record.settings = {{45, sign * 90, NAN}, 30, true, true, AccuracyMode::Absolute};
    ReferenceCapture capture;
    assert(capture.start(record, 0));
    assert(isnan(capture.record().settings.angles.roll));
    capture.update(f, kReferenceSettleUs);
    assert(capture.axis(0).count == 0 && capture.axis(1).count == 1 && capture.axis(2).count == 1);
    near(capture.axis(2).rmse, 0);
    assert(capture.stop(kReferenceSettleUs + 1));

    record.baseline = p.baseline();
    record.settings = {{NAN, sign * -0.5f, 0.5f}, 30, false, true, AccuracyMode::Auto};
    assert(capture.start(record, 6000000));
    assert(capture.record().settings.mode == AccuracyMode::Relative);
    for (unsigned i = 0; i < 600; ++i) f = tick(89.5f, static_cast<Stage>(i % StageCount));
    assert(f.ready && f.alertReady && (f.alertAxes & 4));
    capture.update(f, 6000000 + kReferenceSettleUs);
    for (unsigned i = 0; i < StageCount; ++i) {
      const auto stage = static_cast<Stage>(i);
      assert(capture.axis(stage, 0).count == 0);
      assert(capture.axis(stage, 2).count == 1);
      near(capture.axis(stage, 2).mae, 0, 0.0002);
    }
  }

  ReferenceRecord record;
  record.stage = Raw;
  record.settings = {{179.9f, NAN, NAN}, 30, true};
  ReferenceCapture capture;
  assert(capture.start(record, 0));
  InclinationPipeline p;
  for (unsigned i = 1; i <= 20; ++i) p.update(sample(i, 179.9f), {});
  for (unsigned i = 21; i <= 32; ++i) {
    const auto f = p.update(sample(i, i % 2 ? -179.9f : 179.9f), {});
    capture.update(f, kReferenceSettleUs + i * config::kSampleIntervalUs);
  }
  near(capture.axis(0).mae, 0.1, 0.00005);
  near(capture.axis(0).peakToPeak, 0.2, 0.00005);
  near(capture.axis(0).maxError, 0.2, 0.00005);

  InclinationPipeline inverted;
  InclinationFrame f;
  unsigned seq = 1;
  for (; seq <= 20; ++seq) f = inverted.update(sample(seq, 179.75f, 15), c);
  assert(inverted.setBaseline(f));
  for (unsigned i = 0; i < config::kBaselineCaptureSamples; ++i, ++seq)
    f = inverted.update(sample(seq, 179.75f, 15), c);
  assert(f.baselineStages == kAllStages);
  for (unsigned i = 0; i < 600; ++i, ++seq) f = inverted.update(sample(seq, -179.75f, 15), c);
  near(f.relative.roll, 0.5, 0.001);
  near(f.relative.pitch, 0, 0.0002);
  near(f.relative.tilt, 0.482963, 0.001);
}

void comparison() {
  constexpr const char* labels[] = {"Raw", "Calibrated", "Complementary", "Standalone",
                                    "Comp+Kalman", "MovingAverage", "HybridFinal"};
  SignalStatistics staticStats[StageCount];
  InclinationPipeline p;
  const auto c = calibrated();
  unsigned n = 1;
  uint32_t rng = 123456789;
  for (; n < 3001; ++n) {
    rng = 1664525u * rng + 1013904223u;
    const float noise = (float(rng >> 8) / 16777216.0f - 0.5f) * 0.28f;
    const float spike = n % 173 == 0 ? 1.4f : 0.0f;
    const auto frame = p.update(sample(n, 0.6f + noise + spike, -0.3f - noise * 0.4f), c);
    if (n < 501) continue;
    for (unsigned i = 0; i < StageCount; ++i) {
      staticStats[i].add(frame.stages[i].tilt);
    }
  }
  for (unsigned i = 0; i < StageCount; ++i) {
    assert(staticStats[i].count() == 2500);
    std::printf("static n=%llu stage=%-16s SD=%.5f deg P-P=%.5f deg\n",
                (unsigned long long)staticStats[i].count(), labels[i],
                staticStats[i].standardDeviation(), staticStats[i].peakToPeak());
  }
  assert(staticStats[Final].standardDeviation() < staticStats[Raw].standardDeviation());
  const auto wide = tilt::fromAxes(45, 45);
  const auto paperWide = tilt::paperAxes(tilt::gravityVector(wide));
  const float paperApproximation = hypotf(paperWide.roll, paperWide.pitch);
  near(wide.tilt, 60, 0.0001);
  near(paperApproximation, 54.08327, 0.0001);
  std::printf("45/45 deg geometry = %.5f deg, small-angle approximation = %.5f deg\n",
              wide.tilt, paperApproximation);

  for (const float step : {0.10f, 0.20f, 0.30f, 0.50f, 5.0f}) {
    p.reset();
    for (unsigned i = 1; i < 100; ++i) p.update(sample(i), c);
    unsigned lastOutside = 0;
    InclinationFrame f;
    for (unsigned i = 0; i < 500; ++i) {
      const float rate = i == 0 ? step / 0.020f : 0;
      f = p.update(sample(100 + i, step, 0, {rate, 0, 0}), c);
      if (fabsf(f.stages[Final].tilt - step) > step * 0.02f) lastOutside = i + 1;
    }
    near(f.stages[Final].tilt, step, 0.0005);
    assert(lastOutside <= 100);
    std::printf("ideal step %.2f deg: final %.5f deg, sustained 2%% settling %.2f s\n",
                step, f.stages[Final].tilt, lastOutside * 0.02);
  }

  for (const float angle : {-1.0f, -0.75f, -0.50f, -0.25f, 0.0f, 0.25f, 0.50f, 0.75f, 1.0f}) {
    p.reset();
    InclinationFrame f;
    for (unsigned i = 1; i <= 25; ++i) f = p.update(sample(i, angle, angle / 2), c);
    for (unsigned i = 0; i < StageCount; ++i) {
      assert(f.states[i] == StageState::Ready);
      near(f.stages[i].roll, angle, 1e-4);
      near(f.stages[i].pitch, angle / 2, 1e-4);
    }
  }

  const tilt::Mounting rotated{2, -1, 3}, reflected{2, 1, 3};
  assert(rotated.valid() && !reflected.valid());
  FilterSettings oriented;
  oriented.mounting = rotated;
  assert(p.configure(oriented));
  InclinationFrame f;
  for (unsigned i = 1; i <= 180000; ++i) f = p.update(sample(i, 0, 26), c);
  near(f.stages[Final].roll, 26, 1e-4);
  assert(p.setBaseline(f, Hybrid));
  for (unsigned i = 180001; i < 180001 + config::kBaselineCaptureSamples; ++i)
    f = p.update(sample(i, 0, 26), c, StandaloneKalman);
  near(f.relative.tilt, 0, 1e-4);
  assert(f.baselineSource == Hybrid);

}

void replay(const char* path) {
  std::ifstream input(path);
  std::string line;
  if (!std::getline(input, line)) throw std::runtime_error("Cannot read replay CSV");
  if (line != "time_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c,status,ref_tilt_deg") {
    throw std::runtime_error("Unexpected replay header");
  }

  InclinationPipeline p;
  SignalStatistics stats[StageCount];
  unsigned seq = 0;
  int64_t previousUs = 0;
  while (std::getline(input, line)) {
    if (line.empty()) continue;
    Sample s;
    long long timeUs = 0;
    unsigned status = 0;
    float reference = NAN;
    char extra;
    const int fields = std::sscanf(line.c_str(), "%lld,%f,%f,%f,%f,%f,%f,%f,%u,%f%c",
       &timeUs, &s.accelerationG.x, &s.accelerationG.y, &s.accelerationG.z,
       &s.gyroDps.x, &s.gyroDps.y, &s.gyroDps.z, &s.temperatureC, &status, &reference, &extra);
    if ((fields != 9 && fields != 10) || status > 1 || timeUs <= previousUs) {
      throw std::runtime_error("Invalid or out-of-order replay row");
    }
    s.sequence = ++seq;
    s.timeUs = previousUs = timeUs;
    s.status = status == 1 ? SampleStatus::Valid : SampleStatus::I2cError;
    const auto frame = p.update(s, calibrated());
    if (!frame.ready) continue;
    for (unsigned i = 0; i < StageCount; ++i) {
      stats[i].add(frame.stages[i].tilt, timeUs * 1e-6, reference);
    }
  }
  if (stats[Final].count() == 0) throw std::runtime_error("Replay contains no ready frames");
  for (unsigned i = 0; i < StageCount; ++i) {
    const auto& s = stats[i];
    std::printf("replay stage %u N=%llu SD=%.5f P-P=%.5f drift=%.5f/hour",
                i, (unsigned long long)s.count(), s.standardDeviation(), s.peakToPeak(), s.driftPerHour());
    if (s.referenceCount()) std::printf(" MAE=%.5f RMSE=%.5f", s.mae(), s.rmse());
    std::puts("");
  }
}
} // namespace

int main(int argc, char** argv) {
  geometry();
  individualFilters();
  statistics();
  calibration();
  intermittentCalibrationAndConcurrentStages();
  referenceCapture();
  relativeAccuracy();
  filteredRelativeAccuracy();
  fullRangeOrientation();
  singularBaselineAndAccuracy();
  pipelineValidityAndBaseline();
  vectorKalman();
  nodeFusionContinuity();
  baselineCapture();
  comparison();
  if (argc == 2) replay(argv[1]);
  std::puts("15 DSP, baseline and accuracy test groups passed");
}
