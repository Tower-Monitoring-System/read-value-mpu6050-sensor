#pragma once
#include "../Config.h"
#include "../SensorCalibration/SensorCalibration.h"
#include "../ComplementaryFilter/ComplementaryFilter.h"
#include "../KalmanFilter/KalmanFilter.h"
#include "../MovingAverageFilter/MovingAverageFilter.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace imu {

enum Stage : uint8_t { Raw, Calibrated, Complementary, StandaloneKalman, Hybrid, MovingAverage, Final, StageCount };
enum class StageState : uint8_t {
  SensorUnavailable, InvalidAcceleration, WaitingForGyro, InvalidGyro, Dynamic, Pose,
  Gap, WarmingUp, Ready, Prediction, Partial
};
inline bool stageHasData(StageState state) {
  return state == StageState::Ready || state == StageState::Prediction || state == StageState::Partial;
}
inline bool accelerometerOnly(Stage stage) {
  return stage == Raw || stage == Calibrated || stage == StandaloneKalman || stage == MovingAverage;
}

struct FilterSettings {
  float alpha = config::kComplementaryAlpha;
  float q = config::kKalmanQ, r = config::kKalmanR;
  float thresholdDeg = config::kAlertThresholdDeg;
  size_t window = config::kMovingAverageSize;
  tilt::Mounting mounting{config::kMountingX, config::kMountingY, config::kMountingZ};
};

struct InclinationFrame {
  Angles stages[StageCount];
  StageState states[StageCount]{};
  Angles relative;
  bool gap = false, dynamic = false, unsuitablePose = false, gyroPrediction = false;
  bool ready = false, alertReady = false, baselineSet = false, stable = false;
  Stage baselineSource = Final;
  bool baselineFallback = false;
  uint8_t alertAxes = 0;
};

class InclinationPipeline {
 public:
  explicit InclinationPipeline(const FilterSettings& settings = {});
  bool configure(const FilterSettings& settings);
  InclinationFrame update(const Sample& sample, const CalibrationData& calibration, Stage selected = Final);
  void reset();
  void resetFusion();
  bool setBaseline(const InclinationFrame& current, Stage source = Final, bool accelFallback = false);
  void clearBaseline();

 private:
  struct Window {
    explicit Window(size_t size) : x(size), y(size), z(size) {}
    void reset() { x.reset(); y.reset(); z.reset(); }
    Angles update(Angles a);
    MovingAverageFilter x, y, z;
  };

  FilterSettings settings_;
  ComplementaryFilter roll_, pitch_;
  KalmanFilter standalone_, hybrid_;
  Window accelWindow_, fusionWindow_;
  Angles baselineAngles_;
  Vec3 baselineGravity_, stationaryGravity_, stationaryGyro_;
  int64_t lastUs_ = 0, lastGravityUs_ = 0, lastFusionGravityUs_ = 0;
  uint32_t lastSequence_ = 0;
  unsigned stationarySamples_ = 0;
  Stage baselineSource_ = Final;
  bool haveSample_ = false, baselineSet_ = false, baselineFallback_ = false;

  void evaluateStationary(Vec3 a, Vec3 gyro, bool gyroConfirmed, bool valid);
  Angles relativeToBaseline(Angles current) const;
};

} // namespace imu
