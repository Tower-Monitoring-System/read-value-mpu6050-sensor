#include "SerialConsole.h"
#include <Arduino.h>
#include "../TiltCalculator/TiltCalculator.h"

namespace monitor {
namespace {

constexpr const char* kStages[] = {"raw", "calibrated", "complementary", "kalman",
                                  "hybrid", "moving-average", "paper-approx", "median", "temperature"};

void help() {
  Serial.println("H help | DEV/REL log mode | 0 or T <roll> <pitch> reference capture | X cancel capture");
  Serial.println("G gyro calibration | C cancel | B set baseline | U clear baseline | I reconnect");
  Serial.println("R reset statistics | D <0|1> DLPF | M <0..8> stage | F <alpha> <Q> <R> <N> <threshold>");
  Serial.println("ACC <offsetXg> <offsetYg> <offsetZg> <scaleX> <scaleY> <scaleZ>");
  Serial.println("TEMP <Tref> <Tmin> <Tmax> <Gx> <Gy> <Gz> <Ax> <Ay> <Az> slopes per C");
}

} // namespace

void SerialConsole::begin() {
  Serial.println("MPU6050 Inclination Monitor | ESP32 | 50 Hz");
  Serial.println("Send WIFI to set the access point name and password (newline enabled)");
  if (development_) help();
}

bool SerialConsole::parseWifi() {
  if (wifiInput_ != WifiInput::Idle && !strcmp(line_, "/cancel")) {
    wifiInput_ = WifiInput::Idle;
    Serial.println("Wi-Fi setup cancelled");
  } else if (wifiInput_ == WifiInput::Ssid) {
    if (!validApSsid(line_)) {
      Serial.println("Invalid SSID. Enter a name of 1 to 32 bytes:");
      return true;
    }
    memcpy(wifiSsid_, line_, length_ + 1);
    wifiInput_ = WifiInput::Password;
    Serial.println("Enter the new WPA2 password (8 to 63 printable ASCII characters):");
  } else if (wifiInput_ == WifiInput::Password) {
    if (!validApPassword(line_)) {
      Serial.println("Invalid password. Enter 8 to 63 printable ASCII characters or /cancel:");
      return true;
    }
    if (saveAccessPoint(wifiSsid_, line_)) {
      wifiInput_ = WifiInput::Idle;
      Serial.println("Wi-Fi settings saved. Press EN/RESET to apply.");
    } else {
      Serial.println("Could not save Wi-Fi settings. Re-enter the password to retry or /cancel.");
    }
  } else if (!strcmp(line_, "WIFI")) {
    wifiInput_ = WifiInput::Ssid;
    Serial.println("Enter the new SSID (1 to 32 bytes) or /cancel:");
  } else if (!strcmp(line_, "WIFI RESET")) {
    Serial.println(clearAccessPoint() ? "Saved Wi-Fi settings cleared. Press EN/RESET to apply."
                                      : "Could not clear saved Wi-Fi settings.");
  } else {
    return false;
  }
  return true;
}

void SerialConsole::parse() {
  if (parseWifi()) return;
  Command c{};
  float roll = 0, pitch = 0;
  int setting = 0, window = 0;
  char extra;
  if (!strcmp(line_, "H")) { help(); return; }
  if (!strcmp(line_, "DEV") || !strcmp(line_, "REL")) {
    development_ = line_[0] == 'D';
    Serial.println(development_ ? "Development serial" : "Release serial");
    return;
  }
  if (!strcmp(line_, "0") || (sscanf(line_, "T %f %f %c", &roll, &pitch, &extra) == 2 &&
                               isfinite(roll) && isfinite(pitch) &&
                               fabsf(roll) <= 75 && fabsf(pitch) <= 75)) {
    c.action = Action::StartReference;
    c.reference = imu::tilt::fromAxes(roll, pitch);
  } else if (!strcmp(line_, "X")) c.action = Action::CancelReference;
  else if (!strcmp(line_, "I")) c.action = Action::Reconnect;
  else if (!strcmp(line_, "G")) c.action = Action::Calibrate;
  else if (!strcmp(line_, "C")) c.action = Action::CancelCalibration;
  else if (!strcmp(line_, "B")) c.action = Action::Baseline;
  else if (!strcmp(line_, "U")) c.action = Action::ClearBaseline;
  else if (!strcmp(line_, "R")) c.action = Action::ResetStats;
  else if (sscanf(line_, "D %d %c", &setting, &extra) == 1 && (setting == 0 || setting == 1)) {
    c.action = Action::Dlpf;
    c.argument = setting ? config::kDlpf : 0;
  } else if (sscanf(line_, "M %d %c", &setting, &extra) == 1 &&
             setting >= 0 && setting < imu::StageCount) {
    c.action = Action::Select;
    c.argument = setting;
  } else if (sscanf(line_, "F %f %f %f %d %f %c", &c.filters.alpha, &c.filters.q, &c.filters.r,
                    &window, &c.filters.thresholdDeg, &extra) == 5 &&
             isfinite(c.filters.alpha) && c.filters.alpha >= 0 && c.filters.alpha < 1 &&
             isfinite(c.filters.q) && c.filters.q >= 0 && isfinite(c.filters.r) && c.filters.r > 0 &&
             isfinite(c.filters.thresholdDeg) && c.filters.thresholdDeg > 0 &&
             window > 0 && static_cast<size_t>(window) <= config::kMovingAverageSize) {
    c.action = Action::FilterParameters;
    c.filters.window = window;
  } else if (sscanf(line_, "ACC %f %f %f %f %f %f %c", &c.accel.offsetG.x, &c.accel.offsetG.y,
                    &c.accel.offsetG.z, &c.accel.scale.x, &c.accel.scale.y, &c.accel.scale.z,
                    &extra) == 6 && c.accel.valid()) {
    c.action = Action::SaveAccel;
  } else if (sscanf(line_, "TEMP %f %f %f %f %f %f %f %f %f %c", &c.temperature.referenceC,
                    &c.temperature.minimumC, &c.temperature.maximumC, &c.temperature.gyroDpsPerC.x,
                    &c.temperature.gyroDpsPerC.y, &c.temperature.gyroDpsPerC.z,
                    &c.temperature.accelerationGPerC.x, &c.temperature.accelerationGPerC.y,
                    &c.temperature.accelerationGPerC.z, &extra) == 9) {
    c.action = Action::TemperatureModel;
  } else {
    Serial.println("Invalid command. Send H for commands.");
    return;
  }
  const uint32_t ticket = runtime_.submit(c);
  if (ticket) Serial.printf("Command %lu queued\n", static_cast<unsigned long>(ticket));
  else Serial.println("Command queue unavailable");
}

void SerialConsole::reportReference() {
  Serial.println("Reference capture, angles in degrees");
  for (unsigned i = 0; i < imu::StageCount + 2u; ++i) {
    const bool stage = i < imu::StageCount;
    const StatsView& s = stage ? data_.referenceStats[i] : data_.referenceAxes[i - imu::StageCount];
    if (!s.count) continue;
    Serial.printf("%s N=%lu mean=%.*f SD=%.*f P-P=%.*f trend=%.*f/h MAE=%.*f RMSE=%.*f\n",
                  stage ? kStages[i] : (i == imu::StageCount ? "final-X" : "final-Y"),
                  static_cast<unsigned long>(s.count), config::kDisplayDecimals, s.mean,
                  config::kDisplayDecimals, s.sd, config::kDisplayDecimals, s.peakToPeak,
                  config::kDisplayDecimals, s.drift, config::kDisplayDecimals, s.mae,
                  config::kDisplayDecimals, s.rmse);
  }
  if (!data_.referenceStats[imu::Final].count) Serial.println("No ready reference samples");
}

void SerialConsole::poll() {
  for (unsigned i = 0; i < 64 && Serial.available(); ++i) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\r' || ch == '\n') {
      line_[length_] = '\0';
      if (overflow_) Serial.println("Command too long");
      else if (length_) parse();
      memset(line_, 0, length_);
      length_ = 0;
      overflow_ = false;
    } else if (ch != '\0' && length_ < sizeof(line_) - 1 && !overflow_) line_[length_++] = ch;
    else overflow_ = true;
  }

  if (wifiInput_ != WifiInput::Idle || !runtime_.snapshot(data_)) return;
  const auto& sample = data_.sample;
  const auto& angles = data_.angles;
  if (sample.status != lastSensor_) {
    if (sample.status == imu::SampleStatus::Valid || lastSensor_ == imu::SampleStatus::Valid ||
        sample.status == imu::SampleStatus::Offline) Serial.println(sampleStatus(sample.status));
    lastSensor_ = sample.status;
  }
  if (data_.calibrationState != lastCalibration_) {
    Serial.printf("Calibration %s\n", calibrationStatus(data_.calibrationState));
    lastCalibration_ = data_.calibrationState;
  }
  if (data_.referenceState != lastReference_) {
    Serial.printf("Reference %s\n", referenceStatus(data_.referenceState));
    if (data_.referenceState == ReferenceState::Complete) reportReference();
    lastReference_ = data_.referenceState;
  }
  if (data_.commandTicket != lastCommand_) {
    Serial.printf("Command %lu %s\n", static_cast<unsigned long>(data_.commandTicket),
                  data_.commandOk ? "applied" : "rejected");
    lastCommand_ = data_.commandTicket;
  }
  if (angles.alertAxes != lastAlert_) {
    if (angles.alertAxes) Serial.printf("Tilt threshold exceeded, axis mask %u\n", angles.alertAxes);
    lastAlert_ = angles.alertAxes;
  }

  if (sample.timeUs - lastPrintUs_ < (development_ ? 125000 : 5000000)) return;
  lastPrintUs_ = sample.timeUs;
  if (development_) {
    const auto& raw = angles.stages[imu::Raw];
    const auto& fused = angles.stages[imu::Complementary];
    const bool valid = sample.status == imu::SampleStatus::Valid;
    const int p = config::kDisplayDecimals;
    if (!valid && sample.status != imu::SampleStatus::Saturated) {
      Serial.printf("us=%lld seq=%lu cal=%s jitterUs=%ld status=%s\n",
                    static_cast<long long>(sample.timeUs), static_cast<unsigned long>(sample.sequence),
                    calibrationStatus(data_.calibrationState), static_cast<long>(data_.jitterUs),
                    sampleStatus(sample.status));
      return;
    }
    Serial.printf("us=%lld seq=%lu rawcounts Ax/Ay/Az/Gx/Gy/Gz=%d,%d,%d,%d,%d,%d "
                  "accXY=%.*f,%.*f compXYZ=%.*f,%.*f,%.*f K=%.*f MA=%.*f T=%.*f "
                  "cal=%s jitterUs=%ld status=%s flags=%u%u%u%u\n",
                  static_cast<long long>(sample.timeUs), static_cast<unsigned long>(sample.sequence),
                  sample.counts[0], sample.counts[1], sample.counts[2],
                  sample.counts[4], sample.counts[5], sample.counts[6],
                  p, raw.roll, p, raw.pitch, p, fused.roll, p, fused.pitch, p, fused.tilt,
                  p, angles.stages[imu::Hybrid].tilt, p, angles.stages[imu::Final].tilt,
                  p, valid ? sample.temperatureC : NAN, calibrationStatus(data_.calibrationState),
                  static_cast<long>(data_.jitterUs), sampleStatus(sample.status),
                  angles.gap, angles.dynamic, angles.unsuitablePose, angles.gyroPrediction);
  } else {
    Serial.printf("n=%lu dropped=%lu deadline=%lu i2c=%lu P95/P99=%lu/%lu us heap=%lu stack=%lu B\n",
                  static_cast<unsigned long>(data_.accepted), static_cast<unsigned long>(data_.dropped),
                  static_cast<unsigned long>(data_.missed), static_cast<unsigned long>(data_.i2cErrors),
                  static_cast<unsigned long>(data_.jitterP95), static_cast<unsigned long>(data_.jitterP99),
                  static_cast<unsigned long>(ESP.getFreeHeap()), static_cast<unsigned long>(data_.stackFree));
  }
}

} // namespace monitor
