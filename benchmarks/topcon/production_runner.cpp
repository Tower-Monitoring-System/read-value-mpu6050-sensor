#include "InclinationPipeline/InclinationPipeline.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace {
using namespace imu;
constexpr unsigned kFaces = 6;
constexpr unsigned kMinFaceSamples = 20;
enum Phase : unsigned { Gyro = 7, BaselineCapture, Measure, Motion };

struct Face {
  double total = 0;
  unsigned count = 0;
  double mean() const {
    if (count < kMinFaceSamples) throw std::runtime_error("Insufficient stationary samples on a calibration face");
    return total / count;
  }
};

void accelCalibration(const Face (&faces)[kFaces], SensorCalibration& calibration) {
  AccelCalibration coefficients;
  float* offsets[] = {&coefficients.offsetG.x, &coefficients.offsetG.y, &coefficients.offsetG.z};
  float* scales[] = {&coefficients.scale.x, &coefficients.scale.y, &coefficients.scale.z};
  for (unsigned axis = 0; axis < 3; ++axis) {
    const double positive = faces[2 * axis].mean(), negative = faces[2 * axis + 1].mean();
    *offsets[axis] = float((positive + negative) / 2);
    *scales[axis] = float(2 / (positive - negative));
  }
  if (!calibration.setAccelerometer(coefficients)) throw std::runtime_error("Production rejected six-face calibration");
}

void print(Angles a) { std::printf(",%.9g,%.9g,%.9g", a.roll, a.pitch, a.tilt); }

void describe() {
  std::printf("{\"interval_us\":%u,\"gyro_samples\":%u,\"baseline_samples\":%u,"
              "\"baseline_timeout_ms\":%u,\"alpha\":%.9g,\"moving_average_samples\":%zu,\"dlpf_cfg\":%u,"
              "\"standalone_q\":%.9g,\"standalone_r\":%.9g,\"hybrid_q\":%.9g,\"hybrid_r\":%.9g,"
              "\"mounting\":[%d,%d,%d],\"pipeline_bytes\":%zu,\"frame_bytes\":%zu,\"calibration_bytes\":%zu}\n",
              config::kSampleIntervalUs, config::kCalibrationSamples, config::kBaselineCaptureSamples,
              config::kBaselineCaptureTimeoutMs, config::kComplementaryAlpha, config::kMovingAverageSize,
              unsigned(config::kDlpf), config::kStandaloneGravityKalman.q, config::kStandaloneGravityKalman.r,
              config::kHybridGravityKalman.q, config::kHybridGravityKalman.r, config::kMountingX,
              config::kMountingY, config::kMountingZ, sizeof(InclinationPipeline), sizeof(InclinationFrame),
              sizeof(SensorCalibration));
}

void run() {
  SensorCalibration calibration;
  InclinationPipeline pipeline;
  Face faces[kFaces];
  unsigned previousPhase = 0, previousSequence = 0, processed = 0;
  int64_t previousTime = -1;
  double totalUs = 0, maxUs = 0;
  bool baselineStarted = false;

  for (;;) {
    unsigned phase = 0, sequence = 0, status = 0;
    long long now = 0;
    Sample s;
    const int n = std::scanf("%u %u %lld %u %f %f %f %f %f %f %f", &phase, &sequence, &now, &status,
                             &s.accelerationG.x, &s.accelerationG.y, &s.accelerationG.z,
                             &s.gyroDps.x, &s.gyroDps.y, &s.gyroDps.z, &s.temperatureC);
    if (n == EOF) break;
    if (n != 11 || phase < 1 || phase > Motion || status > unsigned(SampleStatus::GyroSaturated) ||
        sequence <= previousSequence || now <= previousTime ||
        (previousPhase < Measure && phase < previousPhase) || (previousPhase >= Measure && phase < Measure))
      throw std::runtime_error("Invalid sample, order, phase or timestamp");
    s.sequence = sequence;
    s.timeUs = now;
    s.status = static_cast<SampleStatus>(status);
    if (phase <= kFaces) {
      if (s.status == SampleStatus::Valid && finite(s.accelerationG)) {
        const float a[] = {s.accelerationG.x, s.accelerationG.y, s.accelerationG.z};
        Face& face = faces[phase - 1];
        face.total += a[(phase - 1) / 2];
        ++face.count;
      }
    } else if (phase == Gyro) {
      if (previousPhase != Gyro) {
        accelCalibration(faces, calibration);
        calibration.start(now);
      }
      if (calibration.active()) calibration.update(s, previousPhase == Gyro ? sequence - previousSequence - 1 : 0);
    } else {
      if (!calibration.data().gyroConfirmed) throw std::runtime_error("Production gyro calibration did not complete");
      const auto start = std::chrono::steady_clock::now();
      const auto frame = pipeline.update(s, calibration.data());
      const double elapsed = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - start).count();
      if (phase == BaselineCapture) {
        if (!baselineStarted && frame.stable) baselineStarted = pipeline.setBaseline(frame);
      } else {
        if (pipeline.baseline().valid != kAllStages) throw std::runtime_error("Production baseline did not complete");
        ++processed;
        totalUs += elapsed;
        if (elapsed > maxUs) maxUs = elapsed;
        std::printf("%u,%u,%u", sequence, unsigned(frame.gap), unsigned(frame.dynamic));
        for (unsigned i = 0; i < StageCount; ++i) {
          const auto stage = static_cast<Stage>(i);
          const bool valid = phase == Motion ? stageHasData(frame.states[i]) : frame.usable(stage);
          print(valid ? frame.stages[i] : Angles{});
          const auto relative = valid && !frame.dynamic && stageHasOrientation(frame.states[i])
              ? pipeline.baseline().relative(stage, frame.stages[i], frame.gravity[i]) : Angles{};
          print(relative);
        }
        std::putchar('\n');
      }
    }
    previousPhase = phase;
    previousSequence = sequence;
    previousTime = now;
  }
  if (!processed) throw std::runtime_error("Input has no post-baseline samples");
  const auto& data = calibration.data();
  std::fprintf(stderr,
               "{\"frames\":%u,\"total_update_us\":%.9g,\"max_update_us\":%.9g,"
               "\"accel_offset_g\":[%.9g,%.9g,%.9g],\"accel_correction_scale\":[%.9g,%.9g,%.9g],"
               "\"gyro_bias_dps\":[%.9g,%.9g,%.9g],\"captured_baseline_deg\":[",
               processed, totalUs, maxUs, data.accel.offsetG.x, data.accel.offsetG.y, data.accel.offsetG.z,
               data.accel.scale.x, data.accel.scale.y, data.accel.scale.z, data.gyroBiasDps.x,
               data.gyroBiasDps.y, data.gyroBiasDps.z);
  for (unsigned i = 0; i < StageCount; ++i) {
    const auto a = pipeline.baseline().angles[i];
    std::fprintf(stderr, "%s[", i ? "," : "");
    if (isfinite(a.roll)) std::fprintf(stderr, "%.9g", a.roll);
    else std::fputs("null", stderr);
    std::fprintf(stderr, ",%.9g,%.9g]", a.pitch, a.tilt);
  }
  std::fputs("]}\n", stderr);
}
} // namespace

int main(int argc, char** argv) {
  if (argc == 2 && !std::strcmp(argv[1], "--describe")) {
    describe();
    return 0;
  }
  try {
    run();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
