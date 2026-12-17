#include "SerialConsole.h"
#include <Arduino.h>

namespace monitor {
namespace {

void help() {
  Serial.println("H help | DEV/REL log mode | 0 or T <roll> <pitch> reference capture | X cancel capture");
  Serial.println("T ABS <roll> <pitch> [total] | T REL <roll> <pitch> [total]");
  Serial.println("G gyro calibration | C cancel | B set baseline | B ACC confirm accel-only baseline");
  Serial.println("B CANCEL cancel baseline capture | U clear baseline | I reconnect | ACC LEVEL use level fixture");
  Serial.println("R reset statistics | D <0|1> DLPF | M <0..6> stage | F <alpha> <Q> <R> <N> <threshold>");
  Serial.println("ACC <offsetXg> <offsetYg> <offsetZg> <scaleX> <scaleY> <scaleZ>");
}

bool parseReference(const char* line, ReferenceSettings& settings) {
  if (!strcmp(line, "0")) {
    settings.angles = {0, 0, NAN};
    return true;
  }
  if (strncmp(line, "T ", 2)) return false;
  const char* input = line + 2;
  if (!strncmp(input, "ABS ", 4)) {
    settings.mode = AccuracyMode::Absolute;
    input += 4;
  } else if (!strncmp(input, "REL ", 4)) {
    settings.mode = AccuracyMode::Relative;
    input += 4;
  }
  char extra;
  auto& a = settings.angles;
  if (sscanf(input, "%f %f %f %c", &a.roll, &a.pitch, &a.tilt, &extra) == 3) {
    settings.totalInferred = false;
    return true;
  }
  return sscanf(input, "%f %f %c", &a.roll, &a.pitch, &extra) == 2;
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
  int setting = 0, window = 0;
  char extra;
  if (!strcmp(line_, "H")) { help(); return; }
  if (!strcmp(line_, "DEV") || !strcmp(line_, "REL")) {
    development_ = line_[0] == 'D';
    Serial.println(development_ ? "Development serial" : "Release serial");
    return;
  }
  if (parseReference(line_, c.reference)) {
    c.action = Action::StartReference;
  } else if (!strcmp(line_, "X")) c.action = Action::CancelReference;
  else if (!strcmp(line_, "I")) c.action = Action::Reconnect;
  else if (!strcmp(line_, "G")) c.action = Action::Calibrate;
  else if (!strcmp(line_, "C")) c.action = Action::CancelCalibration;
  else if (!strcmp(line_, "B")) c.action = Action::Baseline;
  else if (!strcmp(line_, "B ACC")) c.action = Action::BaselineAccel;
  else if (!strcmp(line_, "B CANCEL")) c.action = Action::CancelBaseline;
  else if (!strcmp(line_, "ACC LEVEL")) c.action = Action::CalibrateLevel;
  else if (!strcmp(line_, "U")) c.action = Action::ClearBaseline;
  else if (!strcmp(line_, "R")) c.action = Action::ResetStats;
  else if (sscanf(line_, "D %d %c", &setting, &extra) == 1 && (setting == 0 || setting == 1)) {
    c.action = Action::Dlpf;
    c.argument = setting ? config::kDlpf : 0;
  } else if (sscanf(line_, "M %d %c", &setting, &extra) == 1 &&
             setting >= 0 && setting < imu::StageCount) {
    c.action = Action::Select;
    c.argument = setting;
  } else if (sscanf(line_, "F %f %f %f %d %f %c", &c.filters.alpha, &c.filters.standaloneRoll.q,
                    &c.filters.standaloneRoll.r,
                    &window, &c.filters.thresholdDeg, &extra) == 5 &&
             isfinite(c.filters.alpha) && c.filters.alpha >= 0 && c.filters.alpha < 1 &&
             c.filters.standaloneRoll.valid() &&
             isfinite(c.filters.thresholdDeg) && c.filters.thresholdDeg > 0 &&
             window > 0 && static_cast<size_t>(window) <= config::kMovingAverageSize) {
    c.action = Action::FilterParameters;
    c.filters.window = window;
    c.filters.standalonePitch = c.filters.hybridRoll = c.filters.hybridPitch = c.filters.standaloneRoll;
  } else if (sscanf(line_, "ACC %f %f %f %f %f %f %c", &c.accel.offsetG.x, &c.accel.offsetG.y,
                    &c.accel.offsetG.z, &c.accel.scale.x, &c.accel.scale.y, &c.accel.scale.z,
                    &extra) == 6 && c.accel.valid()) {
    c.action = Action::SaveAccel;
  } else {
    Serial.println("Invalid command. Send H for commands.");
    return;
  }
  const uint32_t ticket = runtime_.submit(c);
  if (ticket) Serial.printf("Command %lu queued\n", static_cast<unsigned long>(ticket));
  else Serial.println("Command queue unavailable");
}

void SerialConsole::reportReference() {
  Serial.printf("Reference capture (%s), common timestamps, angles in degrees\n",
                accuracyModeName(data_.reference.settings.mode));
  constexpr const char* labels[] = {"X", "Y", "Z"};
  for (unsigned stage = 0; stage < imu::StageCount; ++stage) {
    for (unsigned i = 0; i < 3; ++i) {
      const auto& s = data_.referenceAxes[stage][i];
      if (!s.count) continue;
      Serial.printf("%s %s N=%lu SD=%.5f P-P=%.5f trend=%.5f/h", kStageNames[stage], labels[i],
                    static_cast<unsigned long>(s.count), s.sd, s.peakToPeak, s.drift);
      if (isfinite(s.mae)) Serial.printf(" MAE=%.5f RMSE=%.5f max=%.5f bias=%.5f\n",
                                       s.mae, s.rmse, s.maxError, s.meanError);
      else Serial.println(" MAE=N/A RMSE=N/A max=N/A bias=N/A");
    }
  }
  if (!data_.referenceAxes[data_.reference.stage][2].count) Serial.println("No common ready samples");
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
  if (data_.reference.state != lastReference_) {
    Serial.printf("Reference %s (%s)\n", referenceStatus(data_.reference.state),
                  accuracyModeName(data_.reference.settings.mode));
    if (data_.reference.state == ReferenceState::Complete || data_.reference.state == ReferenceState::Stopped)
      reportReference();
    lastReference_ = data_.reference.state;
  }
  if (angles.baselineCapture.state != lastBaseline_) {
    lastBaseline_ = angles.baselineCapture.state;
    Serial.printf("Baseline %s, %lu/%lu samples\n", baselineStatus(lastBaseline_),
                  static_cast<unsigned long>(angles.baselineCapture.accepted),
                  static_cast<unsigned long>(config::kBaselineCaptureSamples));
  }
  if (data_.commandTicket != lastCommand_) {
    const auto& result = data_.commands[data_.commandTicket % Telemetry::kReceipts];
    Serial.printf("Command %lu: %s\n", static_cast<unsigned long>(result.id), commandReason(result.reason));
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
