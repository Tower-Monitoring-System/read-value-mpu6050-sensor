#include "InclinationPipeline/InclinationPipeline.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>

namespace {
using namespace imu;
constexpr const char* kLabels[] = {"Raw", "Calibrated", "Complementary", "Standalone",
                                  "Comp+Kalman", "MovingAverage", "HybridFinal"};
constexpr Stage kChanged[] = {StandaloneKalman, Hybrid, Final};
constexpr Vec3 kBias{12, -17, 6};
constexpr double kRad = 3.14159265358979323846 / 180;

Sample input(unsigned seq, float roll, float pitch, float bodyRateX = 0) {
  Sample s;
  s.sequence = seq;
  s.timeUs = int64_t(seq) * config::kSampleIntervalUs;
  s.status = SampleStatus::Valid;
  const double phi = roll * kRad, theta = pitch * kRad;
  s.accelerationG = {float(-sin(theta)), float(sin(phi) * cos(theta)), float(cos(phi) * cos(theta))};
  s.gyroDps = {kBias.x + bodyRateX, kBias.y, kBias.z};
  s.temperatureC = 25;
  return s;
}

void stationary(const CalibrationData& c) {
  constexpr float roll = 0.6f, pitch = -0.3f;
  const double target = acos(cos(roll * kRad) * cos(pitch * kRad)) / kRad;
  InclinationPipeline p;
  SignalStatistics stats[StageCount];
  uint32_t rng = 123456789;
  for (unsigned n = 1; n <= 3000; ++n) {
    rng = 1664525u * rng + 1013904223u;
    const float noise = (float(rng >> 8) / 16777216.0f - 0.5f) * 0.28f;
    const float spike = n % 173 == 0 ? 1.4f : 0.0f;
    const auto f = p.update(input(n, roll + noise + spike, pitch - noise * 0.4f), c);
    if (n > 500 && f.ready) {
      for (unsigned i = 0; i < StageCount; ++i) stats[i].add(f.stages[i].tilt, NAN, target);
    }
  }
  std::printf("Stationary absolute Z, target %.5f deg\n", target);
  for (unsigned i = 0; i < StageCount; ++i) {
    const auto& s = stats[i];
    std::printf("%-14s N=%llu MAE=%.5f RMSE=%.5f max=%.5f SD=%.5f P-P=%.5f bias=%+.5f\n",
                kLabels[i], static_cast<unsigned long long>(s.count()), s.mae(), s.rmse(),
                s.maxAbsoluteError(), s.standardDeviation(), s.peakToPeak(), s.meanError());
  }
}

struct StepStats {
  float t90 = NAN, settle = 0, overshoot = 0;
  void observe(float value, float target, float seconds, float dt) {
    if (!isfinite(value)) std::abort();
    if (!isfinite(t90) && value >= target * 0.9f) t90 = seconds;
    if (fabsf(value - target) > target * 0.02f) settle = seconds + dt;
    if (value - target > overshoot) overshoot = value - target;
  }
};

void step(const CalibrationData& c) {
  constexpr float target = 0.5f, dt = config::kSampleIntervalUs * 1e-6f;
  std::puts("0.5 deg ideal step, absolute/relative Z, t=0 at first changed sample");
  for (Stage stage : kChanged) {
    InclinationPipeline p;
    InclinationFrame f;
    unsigned seq = 1;
    for (; seq <= 100; ++seq) f = p.update(input(seq, 0, 0), c, stage);
    if (!p.setBaseline(f, stage)) std::abort();
    for (unsigned i = 0; i < config::kBaselineCaptureSamples; ++i, ++seq)
      f = p.update(input(seq, 0, 0), c, stage);
    if (f.baselineStages != kAllStages) std::abort();
    StepStats a, r;
    for (unsigned i = 0; i < 500; ++i, ++seq) {
      f = p.update(input(seq, target, 0, i == 0 ? target / dt : 0), c, stage);
      a.observe(f.stages[stage].tilt, target, i * dt, dt);
      r.observe(f.relative.tilt, target, i * dt, dt);
    }
    std::printf("%-14s t90=%.2f/%.2f s settle=%.2f/%.2f s overshoot=%.5f/%.5f deg\n",
                kLabels[stage], a.t90, r.t90, a.settle < 500 * dt ? a.settle : NAN,
                r.settle < 500 * dt ? r.settle : NAN, a.overshoot, r.overshoot);
  }
}

void orientationAvailability(const CalibrationData& c) {
  const float rolls[] = {0, -45, 45, -90, 90, -135, 135, 180};
  const float pitches[] = {0, -45, 45, -80, 80, -89, 89, -90, 90};
  unsigned ready = 0, captured = 0, tested = 0;
  for (float roll : rolls) {
    for (float pitch : pitches) {
      InclinationPipeline p;
      InclinationFrame f;
      unsigned seq = 1;
      for (; seq <= 30; ++seq) f = p.update(input(seq, roll, pitch), c);
      ++tested;
      if (f.ready) ++ready;
      if (!p.setBaseline(f)) continue;
      for (unsigned i = 0; i < config::kBaselineCaptureSamples; ++i, ++seq)
        f = p.update(input(seq, roll, pitch), c);
      if (f.baselineStages == kAllStages) ++captured;
    }
  }
  std::printf("Full-range pose grid: Final available %u/%u, all baselines captured %u/%u\n",
              ready, tested, captured, tested);
}

void executionTime(const CalibrationData& c) {
  InclinationPipeline p;
  InclinationFrame f;
  unsigned seq = 1;
  for (; seq <= 20; ++seq) f = p.update(input(seq, 0, 0), c);
  if (!p.setBaseline(f)) std::abort();
  for (unsigned i = 0; i < config::kBaselineCaptureSamples; ++i, ++seq)
    f = p.update(input(seq, 0, 0), c);
  if (f.baselineStages != kAllStages) std::abort();

  std::array<Sample, 256> samples;
  for (unsigned i = 0; i < samples.size(); ++i)
    samples[i] = input(0, 0.6f + 0.04f * sinf(i * 0.2f), -0.3f);
  constexpr unsigned iterations = 300000;
  std::array<double, 5> times;
  double checksum = 0;
  for (double& time : times) {
    const auto start = std::chrono::steady_clock::now();
    for (unsigned i = 0; i < iterations; ++i, ++seq) {
      auto s = samples[i % samples.size()];
      s.sequence = seq;
      s.timeUs = int64_t(seq) * config::kSampleIntervalUs;
      checksum += p.update(s, c).relative.tilt;
    }
    const auto elapsed = std::chrono::steady_clock::now() - start;
    time = std::chrono::duration<double, std::micro>(elapsed).count() / iterations;
  }
  std::sort(times.begin(), times.end());
  std::printf("Host update with baseline: median %.3f us/frame (%.3f..%.3f), %zu x %u, checksum=%.4f\n",
              times[times.size() / 2], times.front(), times.back(), times.size(), iterations, checksum);
}
} // namespace

int main() {
  CalibrationData c;
  c.gyroConfirmed = true;
  c.gyroBiasDps = kBias;
  stationary(c);
  step(c);
  orientationAvailability(c);
  executionTime(c);
}
