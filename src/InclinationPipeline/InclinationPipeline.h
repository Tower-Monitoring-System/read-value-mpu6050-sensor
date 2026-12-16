#pragma once
#include "../Config.h"
#include "../ImuTypes.h"
#include "../SensorCalibration/SensorCalibration.h"
#include "../ComplementaryFilter/ComplementaryFilter.h"
#include "../KalmanFilter/KalmanFilter.h"
#include "../MovingAverageFilter/MovingAverageFilter.h"
#include "../MedianFilter/MedianFilter.h"
#include "../TemperatureCompensation/TemperatureCompensation.h"

namespace imu {

enum Stage : uint8_t {
  Raw, Calibrated, Complementary, StandaloneKalman, Hybrid, Final,
  PaperApproximation, MedianHybrid, TemperatureHybrid, StageCount
};

struct FilterSettings {
  float alpha = config::kComplementaryAlpha;
  float q = config::kKalmanQ, r = config::kKalmanR;
  float thresholdDeg = config::kAlertThresholdDeg;
  size_t window = config::kMovingAverageSize;
};

struct InclinationFrame {
  Angles stages[StageCount];
  Angles relative;
  bool gap = false, dynamic = false, unsuitablePose = false, gyroPrediction = false;
  bool ready = false, alertReady = false, baselineSet = false, temperatureApplied = false;
  uint8_t alertAxes = 0; // X, Y, absolute-spatial magnitude change
};

class InclinationPipeline {
 public:
  explicit InclinationPipeline(const FilterSettings& settings = {});
  bool configure(const FilterSettings& settings);
  InclinationFrame update(const Sample& sample, const CalibrationData& calibration,
                          Stage experiment = Final);
  void reset();
  bool setBaseline(const InclinationFrame& current);
  void clearBaseline();
  bool configureTemperature(const TemperatureModel& model);

 private:
  FilterSettings settings_;
  ComplementaryFilter roll_, pitch_, paperX_, paperY_, medianRoll_, medianPitch_;
  ComplementaryFilter temperatureRoll_, temperaturePitch_;
  KalmanFilter standalone_, hybrid_, paper_, medianKalman_, temperatureKalman_;
  MovingAverageFilter xAverage_, yAverage_, zAverage_, paperXAverage_, paperYAverage_, paperAverage_;
  MovingAverageFilter medianAverage_, temperatureAverage_;
  MedianFilter median_[3];
  TemperatureCompensation temperature_;
  Angles baselineAngles_;
  Vec3 baselineGravity_;
  int64_t lastUs_ = 0, lastStationaryUs_ = 0, lastExperimentalUs_ = 0;
  uint32_t lastSequence_ = 0;
  bool haveSample_ = false, baselineSet_ = false;
  Stage lastExperiment_ = Final;

  void resetWindows();
  void resetExperiments();
  void updateExperiments(Stage stage, float dt, float periods, Vec3 a, Vec3 gyro,
                         float temperatureC, float gyroBiasTemperatureC, InclinationFrame& frame);
};

} // namespace imu
