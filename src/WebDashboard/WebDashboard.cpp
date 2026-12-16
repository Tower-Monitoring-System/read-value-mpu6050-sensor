#include "WebDashboard.h"
#include "DashboardPage.h"
#include <esp_timer.h>
#include <stdarg.h>

namespace monitor {
namespace {

class Json {
 public:
  Json(char* buffer, size_t capacity) : buffer_(buffer), capacity_(capacity) {}

  void add(const char* format, ...) {
    if (!ok_) return;
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(buffer_ + size_, capacity_ - size_, format, args);
    va_end(args);
    ok_ = n >= 0 && static_cast<size_t>(n) < capacity_ - size_;
    if (ok_) size_ += n;
  }

  void number(double value) {
    if (isfinite(value)) add("%.9g", value);
    else add("null");
  }

  void flag(bool value) { add(value ? "true" : "false"); }

  void angles(imu::Angles a) { numbers(a.roll, a.pitch, a.tilt); }

  template<typename... Rest>
  void numbers(double first, Rest... rest) {
    add("[");
    number(first);
    ((add(","), number(rest)), ...);
    add("]");
  }

  bool ok() const { return ok_; }

 private:
  char* buffer_;
  size_t capacity_, size_ = 0;
  bool ok_ = true;
};

constexpr const char* kControlHeader = "X-Monitor-Control";

} // namespace

void WebDashboard::begin() {
  const char* keys[] = {kControlHeader};
  server_.collectHeaders(keys, 1);
  server_.on("/", HTTP_GET, [this] {
    server_.sendHeader("Content-Security-Policy",
                       "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'");
    server_.send_P(200, "text/html; charset=utf-8", kDashboardPage);
  });
  server_.on("/api/snapshot", HTTP_GET, [this] { snapshot(); });
  server_.on("/api/control", HTTP_POST, [this] { control(); });
  server_.begin();
}

void WebDashboard::snapshot() {
  server_.sendHeader("Cache-Control", "no-store");
  if (!runtime_.snapshot(data_)) {
    server_.send(503, "application/json", "{\"status\":\"Starting\"}");
    return;
  }
  const Telemetry& s = data_;
  const int64_t ageUs = esp_timer_get_time() - s.sample.timeUs;
  const bool fresh = ageUs >= 0 && ageUs <= config::kSnapshotMaxAgeUs;
  const bool valid = fresh && s.sample.status == imu::SampleStatus::Valid;
  const char* status = fresh ? sampleStatus(s.sample.status) : "Stale";
  if (valid && s.angles.dynamic) status = "Dynamic acceleration";
  if (valid && s.angles.unsuitablePose) status = "Mounting out of range";

  Json j(payload_, sizeof(payload_));
  j.add("{\"status\":\"%s\",\"seq\":%lu,\"timeUs\":%lld,\"ageMs\":%.1f,\"nominalHz\":%.4g",
        status, static_cast<unsigned long>(s.sample.sequence), static_cast<long long>(s.sample.timeUs),
        ageUs / 1000.0, config::kSampleRateHz);
  j.add(",\"displayDecimals\":%u,\"pollMs\":%u,\"mode\":%u,\"dlpf\":%u,\"valid\":",
        config::kDisplayDecimals, config::kPollIntervalMs, unsigned(s.stage), unsigned(s.dlpf));
  j.flag(valid);
  j.add(",\"ready\":"); j.flag(valid && s.angles.ready);
  j.add(",\"baseline\":"); j.flag(s.angles.baselineSet);
  j.add(",\"alertReady\":"); j.flag(valid && s.angles.alertReady);
  j.add(",\"alertAxes\":%u,\"temperature\":", valid ? unsigned(s.angles.alertAxes) : 0u);
  j.number(valid ? s.sample.temperatureC : NAN);
  j.add(",\"relative\":"); j.angles(valid ? s.angles.relative : imu::Angles{});
  j.add(",\"stages\":[");
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    if (i) j.add(",");
    j.angles(valid ? s.angles.stages[i] : imu::Angles{});
  }
  j.add("],\"calibration\":\"%s\",\"progress\":[%lu,%u],\"accelConfirmed\":",
        calibrationStatus(s.calibrationState), static_cast<unsigned long>(s.calibrationSamples),
        config::kCalibrationSamples);
  j.flag(s.accelConfirmed);
  j.add(",\"gyroConfirmed\":"); j.flag(s.gyroConfirmed);
  j.add(",\"temperatureApplied\":"); j.flag(valid && s.angles.temperatureApplied);
  j.add(",\"prediction\":"); j.flag(valid && s.angles.gyroPrediction);
  j.add(",\"bias\":");
  j.numbers(s.gyroConfirmed ? s.bias.x : NAN, s.gyroConfirmed ? s.bias.y : NAN,
            s.gyroConfirmed ? s.bias.z : NAN);
  j.add(",\"stats\":{");
  const StatsView& v = s.stats[s.stage];
  j.add("\"n\":%lu,\"angles\":", static_cast<unsigned long>(v.count));
  j.numbers(v.mean, v.sd, v.rms, v.min, v.max, v.peakToPeak, v.drift);
  j.add(",\"periodUs\":"); j.numbers(s.periodMinUs, s.periodMeanUs, s.periodMaxUs);
  j.add(",\"jitterUs\":");
  j.numbers(s.jitterUs, s.jitterSdUs, s.jitterP95, s.jitterP99);
  j.add(",\"timingUs\":");
  j.numbers(s.executionUs, s.maxExecutionUs, s.latencyUs, s.maxLatencyUs);
  j.add(",\"counts\":"); j.numbers(s.i2cErrors, s.dropped, s.missed, s.accepted, s.attempts);
  j.add(",\"resources\":"); j.numbers(ESP.getFreeHeap(), s.stackFree, s.busHz, s.address);
  j.add("},\"reference\":\"%s\",\"command\":[%lu,", referenceStatus(s.referenceState),
        static_cast<unsigned long>(s.commandTicket));
  j.flag(s.commandOk);
  j.add("]}");
  if (j.ok()) server_.send(200, "application/json", payload_);
  else server_.send(500, "application/json", "{\"status\":\"Snapshot too large\"}");
}

void WebDashboard::control() {
  if (server_.header(kControlHeader) != "1") {
    server_.send(403, "text/plain", "Forbidden");
    return;
  }
  const String action = server_.arg("plain");
  Command command{};
  if (action == "baseline") command.action = Action::Baseline;
  else if (action == "clear") command.action = Action::ClearBaseline;
  else if (action == "calibrate") command.action = Action::Calibrate;
  else if (action == "cancel") command.action = Action::CancelCalibration;
  else if (action == "dlpf-off" || action == "dlpf-on") {
    command.action = Action::Dlpf;
    command.argument = action == "dlpf-on" ? config::kDlpf : 0;
  } else if (action.length() == 6 && action.startsWith("mode:") &&
             action[5] >= '0' && action[5] < '0' + imu::StageCount) {
    command.action = Action::Select;
    command.argument = action[5] - '0';
  } else {
    server_.send(400, "text/plain", "Unknown action");
    return;
  }
  const uint32_t ticket = runtime_.submit(command);
  if (!ticket) {
    server_.send(503, "text/plain", "Command queue unavailable");
    return;
  }
  char response[16];
  snprintf(response, sizeof(response), "%lu", static_cast<unsigned long>(ticket));
  server_.send(202, "text/plain", response);
}

} // namespace monitor
