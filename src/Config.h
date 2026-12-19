#pragma once

#include <float.h>
#include <stddef.h>
#include <stdint.h>

namespace config {

constexpr int kSda = 18, kScl = 19;
constexpr uint8_t kMpuAddress = 0; // Detect 0x68 then 0x69. Set an explicit address if both are wired.
constexpr uint32_t kI2cHz = 400000; // Use 100000 for a slower communication test.
constexpr uint16_t kI2cTimeoutMs = 4;
constexpr uint8_t kDlpf = 4;
constexpr uint32_t kSampleIntervalUs = 20000;
constexpr float kSampleRateHz = 1000000.0f / kSampleIntervalUs;
constexpr int64_t kMaxFusionGapUs = 55000;
constexpr float kComplementaryAlpha = 0.98f;
constexpr float kComplementaryMinRateDps = 0.50f;
constexpr uint32_t kMaxRecoverySlots = 5;
constexpr float kMaxRecoveryChord = 0.0174531f; // Unit-vector distance for a 1-degree change.
struct KalmanParameters {
  float q, r; // Unit gravity tangent variance. Q is per nominal sample period.
  constexpr bool valid() const { return q >= 0 && q <= FLT_MAX && r > 0 && r <= FLT_MAX; }
};
constexpr KalmanParameters gravityNoiseFromDegrees(float q, float r) {
  // A small angular displacement in radians equals its unit-sphere tangent displacement.
  constexpr float kDeg2ToRad2 = 0.0003046174197867086f;
  return {q * kDeg2ToRad2, r * kDeg2ToRad2};
}
constexpr KalmanParameters kStandaloneGravityKalman = gravityNoiseFromDegrees(0.001f, 0.03f);
constexpr KalmanParameters kHybridGravityKalman = kStandaloneGravityKalman;
constexpr size_t kMovingAverageSize = 10;
constexpr float kMovingAverageMinResultant = 0.10f;
constexpr float kAlertThresholdDeg = 0.30f;
constexpr float kGravityToleranceG = 0.10f;
constexpr int8_t kMountingX = 1, kMountingY = 2, kMountingZ = 3;
constexpr unsigned kCalibrationSamples = 2000;
constexpr int64_t kCalibrationTimeoutUs = 120000000;
constexpr unsigned kCalibrationMotionWindow = 50;
constexpr int64_t kCalibrationMaxGapUs = 80000;
constexpr unsigned kCalibrationMaxMissesPerWindow = 5;
constexpr float kCalibrationGravityToleranceG = 0.12f;
constexpr float kCalibrationMaxBiasDps = 25.0f;
constexpr float kCalibrationGyroChangeDps = 2.0f;
constexpr float kCalibrationGravityChange = 0.04f;
constexpr float kCalibrationReferenceC = 25.0f;
constexpr float kLevelReferenceChord = 0.174f; // About 10 degrees as a fixture sanity check.
constexpr float kCalibrationAccelSdG = 0.008f, kCalibrationGyroSdDps = 0.20f;
constexpr unsigned kBaselineStableSamples = 15;
constexpr uint32_t kBaselineCaptureSamples = 250;
constexpr uint32_t kBaselineCaptureTimeoutMs = 15000;
constexpr int64_t kBaselineMaxUnobservedUs = 500000;
constexpr float kBaselineGravityChange = 0.0105f;
constexpr float kBaselineRateDps = 0.8f;
constexpr int64_t kReconnectUs = 1000000;
constexpr int64_t kSnapshotMaxAgeUs = 400000;
constexpr uint32_t kBaud = 115200;
constexpr bool kDevelopmentSerial = false;
constexpr unsigned kDisplayDecimals = 3;
constexpr unsigned kPollIntervalMs = 125;
constexpr char kApSsid[] = "MPU6050-Monitor";
#if __has_include("WifiLocal.h")
#include "WifiLocal.h"
#else
constexpr char kApPassword[] = "";
#endif
constexpr uint8_t kApAddress[4] = {192, 168, 4, 1};
constexpr uint8_t kApChannel = 1, kApMaxClients = 3;

static_assert(kSampleIntervalUs > 0 && kMovingAverageSize > 0, "Invalid sample configuration");
static_assert(kStandaloneGravityKalman.valid() && kHybridGravityKalman.valid(), "Invalid Kalman Q/R");
static_assert(kDlpf >= 1 && kDlpf <= 6, "Choose an enabled MPU6050 DLPF setting");
static_assert(kDisplayDecimals <= 6, "Display precision exceeds telemetry precision");
static_assert(sizeof(kApSsid) >= 2 && sizeof(kApSsid) <= 33, "AP SSID must be 1 to 32 bytes");
static_assert(sizeof(kApPassword) == 1 || (sizeof(kApPassword) >= 9 && sizeof(kApPassword) <= 64),
              "AP password must be empty or 8 to 63 printable ASCII characters");

} // namespace config
