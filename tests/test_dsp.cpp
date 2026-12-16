#include "InclinationPipeline/InclinationPipeline.h"
#include "MonitorRuntime/ReferenceCapture.h"
#include "TiltCalculator/TiltCalculator.h"

#include <cassert>
#include <cstdio>
#include <cstdlib>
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
  const auto rates = tilt::eulerRates(30, 40, {0, 0, 10});
  near(rates.x, 7.2668, 0.0002);
  near(rates.y, -5);
  const Angles paper = tilt::paperAxes(tilt::gravityVector({22, 33, NAN}));
  near(paper.roll, -33);
  near(paper.pitch, asin(sin(22 / 57.295779513) * cos(33 / 57.295779513)) * 57.295779513, 2e-5);
  near(tilt::separation(tilt::gravityVector({30, 10, NAN}),
                        tilt::gravityVector({30.1f, 10, NAN})), 0.098481, 2e-5);
}

void individualFilters() {
  ComplementaryFilter c(0.98f);
  assert(std::isnan(c.update(NAN, 20, 0.02f)));
  near(c.update(11, 20, 0.5f), 11);
  near(c.update(12, 2, 0.025f), 0.98 * 11.05 + 0.02 * 12);
  near(c.update(NAN, -2, 0.25f), 0.98 * 11.05 + 0.02 * 12 - 0.5);
  assert(!c.configure(NAN));
  c.reset();
  near(c.update(179, 0, 0), 179);
  assert(c.update(-179, 0, 0.02f) > 179);

  KalmanFilter k(0.001f, 0.03f);
  near(k.update(2), 2);
  const double gain = 0.032 / 0.062;
  near(k.update(3, 2), 2 + gain);
  near(k.gain(), gain);
  near(k.covariance(), 0.03 * gain);
  assert(std::isnan(k.update(NAN)));
  assert(!k.configure(-1, 0));
  k.reset();
  near(k.update(0.35f), 0.35);

  MovingAverageFilter average;
  for (unsigned i = 1; i <= 20; ++i) {
    near(average.update(float(i)), (i + std::max(1u, i > 9 ? i - 9 : 0u)) / 2.0);
    assert(average.ready() == (i >= 10));
  }
  assert(std::isnan(average.update(NAN)));
  average.reset();
  near(average.update(301), 301);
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
  frame = p.update(sample(16, 8, 0, {5, 0, 0}), c, Calibrated);
  near(frame.relative.tilt, 0);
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
  near(frame.relative.tilt, 0);
  near(frame.stages[Final].tilt, 1);
  assert(frame.alertReady && !frame.alertAxes);
  for (unsigned i = 20; i < 600; ++i) frame = p.update(sample(i, 0, 1), c);
  near(frame.stages[Final].tilt, 1, 0.002);
  near(frame.relative.tilt, 1.41418, 0.002);
  assert(frame.alertAxes == 3);

  Sample invalid = sample(600);
  invalid.status = SampleStatus::I2cError;
  frame = p.update(invalid, c);
  assert(!frame.ready && !frame.alertReady && std::isnan(frame.stages[Raw].roll));
  frame = p.update(sample(601, 0, 1, {200, 0, 0}), c);
  assert(frame.gap && !frame.ready);
  near(frame.stages[Complementary].roll, 0, 0.001);
  frame = p.update(sample(610, 0.25f, 0, {200, 0, 0}), c);
  assert(frame.gap && !frame.ready && frame.baselineSet);
  near(frame.stages[Complementary].roll, 0.25);
  frame = p.update(sample(610, 1, 1), c);
  assert(frame.gap && std::isnan(frame.stages[Complementary].roll));
  Sample dynamic = sample(611, 0.25f);
  dynamic.accelerationG.z += 0.4f;
  frame = p.update(dynamic, c);
  assert(frame.dynamic && frame.gyroPrediction && !frame.ready && !frame.alertReady);
  frame = p.update(sample(612, 100, 0), c);
  assert(frame.unsuitablePose && std::isnan(frame.stages[Final].tilt));
  auto clipped = sample(613, 0, 0, {250, 0, 0});
  clipped.status = SampleStatus::GyroSaturated;
  frame = p.update(clipped, c);
  assert(frame.states[Raw] == StageState::Ready && frame.states[StandaloneKalman] == StageState::Ready);
  assert(frame.states[Complementary] == StageState::InvalidGyro);

  FilterSettings settings;
  settings.alpha = 0.95f;
  settings.window = 3;
  assert(p.configure(settings));
  for (unsigned i = 613; i < 616; ++i) frame = p.update(sample(i, 1, 0), c);
  assert(frame.ready && !frame.baselineSet);
  settings.r = NAN;
  assert(!p.configure(settings));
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

  for (const float step : {0.10f, 0.20f, 0.30f, 5.0f}) {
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
  f = p.update(sample(180001, 0, 26), c, StandaloneKalman);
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
  pipelineValidityAndBaseline();
  comparison();
  if (argc == 2) replay(argv[1]);
  std::puts("8 DSP and accuracy test groups passed");
}
