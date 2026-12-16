#include "WebDashboard.h"
#include "DashboardPage.h"
#include <esp_timer.h>
#include <stdarg.h>
#include <stdlib.h>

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
  server_.on("/api/command", HTTP_GET, [this] { commandReceipt(); });
  server_.begin();
}

void WebDashboard::snapshot() {
  server_.sendHeader("Cache-Control", "no-store");
  if (!runtime_.snapshot(data_)) {
    server_.send(503, "application/json", "{\"status\":\"Starting\"}");
    return;
  }
  const Telemetry& s = data_;
  const int64_t nowUs = esp_timer_get_time();
  const int64_t ageUs = nowUs - s.sample.timeUs;
  const bool fresh = ageUs >= 0 && ageUs <= config::kSnapshotMaxAgeUs;
  const bool valid = fresh && imu::hasAcceleration(s.sample.status);
  const char* status = fresh ? sampleStatus(s.sample.status) : "Data stale";
  if (valid && s.angles.dynamic) status = "Dynamic acceleration";
  if (valid && s.angles.unsuitablePose) status = "Mounting out of range";

  Json j(payload_, sizeof(payload_));
  j.add("{\"status\":\"%s\",\"seq\":%lu,\"timeUs\":%lld,\"nominalHz\":%.4g,\"actualHz\":",
        status, static_cast<unsigned long>(s.sample.sequence), static_cast<long long>(s.sample.timeUs),
        config::kSampleRateHz);
  j.number(s.actualHz);
  j.add(",\"validAgeMs\":");
  j.number(s.lastValidUs ? (nowUs - s.lastValidUs) / 1000.0 : NAN);
  j.add(",\"displayDecimals\":%u,\"pollMs\":%u,\"mode\":%u,\"dlpf\":%u",
        config::kDisplayDecimals, config::kPollIntervalMs, unsigned(s.stage), unsigned(s.dlpf));
  j.add(",\"baseline\":"); j.flag(s.angles.baselineSet);
  j.add(",\"baselineAvailable\":"); j.flag(valid && s.angles.ready);
  j.add(",\"alertAxes\":%u,\"temperature\":", valid ? unsigned(s.angles.alertAxes) : 0u);
  j.number(valid ? s.sample.temperatureC : NAN);
  j.add(",\"relative\":"); j.angles(valid ? s.angles.relative : imu::Angles{});
  j.add(",\"stages\":[");
  for (uint8_t i = 0; i < imu::StageCount; ++i) {
    if (i) j.add(",");
    const bool hasData = valid && imu::stageHasData(s.angles.states[i]);
    using State = imu::StageState;
    const auto readiness = s.angles.states[i];
    const char* reason = valid ? stageStatus(readiness) : status;
    const bool waiting = readiness == State::WaitingForGyro || readiness == State::WarmingUp ||
                         readiness == State::ModelUnavailable;
    const char* state = hasData ? (readiness == State::Ready ? "Ready" : "Limited")
                        : valid && waiting ? "Waiting" : "Invalid";
    j.add("{\"id\":%u,\"name\":\"%s\",\"state\":\"%s\",\"reason\":\"%s\",\"valid\":",
          unsigned(i), kStageNames[i], state, reason);
    j.flag(hasData);
    j.add(",\"value\":"); j.angles(hasData ? s.angles.stages[i] : imu::Angles{});
    j.add(",\"timeUs\":");
    if (hasData) j.add("%lld", static_cast<long long>(s.sample.timeUs));
    else j.add("null");
    j.add(",\"count\":%lu,\"continuity\":%lu}", static_cast<unsigned long>(s.stageSamples[i]),
          static_cast<unsigned long>(s.continuity[i]));
  }
  const bool calibrating = s.calibrationState == imu::CalibrationState::Checking ||
                           s.calibrationState == imu::CalibrationState::Collecting;
  j.add("],\"calibration\":\"%s\",\"progress\":[%lu,%u],\"calibrating\":",
        calibrationStatus(s.calibrationState), static_cast<unsigned long>(s.calibrationSamples),
        config::kCalibrationSamples);
  j.flag(calibrating);
  j.add(",\"accuracyAvailable\":");
  j.flag(valid && s.connected && !calibrating && !s.angles.dynamic && !s.angles.unsuitablePose &&
         s.angles.states[s.stage] == imu::StageState::Ready);
  j.add(",\"calibrationIssue\":\"%s\",\"calibrationCounts\":[",
        calibrationIssue(s.calibrationIssues.last));
  for (unsigned i = 1; i < static_cast<unsigned>(imu::CalibrationIssue::Count); ++i) {
    if (i > 1) j.add(",");
    j.add("%lu", static_cast<unsigned long>(s.calibrationIssues.events[i]));
  }
  j.add("],\"accelConfirmed\":"); j.flag(s.accelConfirmed);
  j.add(",\"bias\":");
  j.numbers(s.gyroConfirmed ? s.bias.x : NAN, s.gyroConfirmed ? s.bias.y : NAN,
            s.gyroConfirmed ? s.bias.z : NAN);
  j.add(",\"stats\":{");
  const StatsView& v = s.stats[s.stage];
  j.add("\"n\":%lu,\"angles\":", static_cast<unsigned long>(v.count));
  j.numbers(v.mean, v.sd, v.rms, v.min, v.max, v.peakToPeak, v.drift);
  j.add(",\"periodUs\":"); j.numbers(s.periodMinUs, s.periodMeanUs, s.periodMaxUs);
  j.add(",\"jitterUs\":"); j.numbers(s.jitterUs, s.jitterSdUs, s.jitterP95, s.jitterP99);
  j.add(",\"timingUs\":"); j.numbers(s.executionUs, s.maxExecutionUs, s.latencyUs, s.maxLatencyUs);
  j.add(",\"counts\":"); j.numbers(s.i2cErrors, s.dropped, s.missed, s.accepted, s.attempts);
  j.add(",\"resources\":"); j.numbers(ESP.getFreeHeap(), s.stackFree, s.busHz, s.address);
  const auto& r = s.reference;
  j.add("},\"accuracy\":{\"status\":\"%s\",\"stage\":%u,\"stageName\":\"%s\",\"dlpf\":%u,"
        "\"calibration\":\"%s\",\"duration\":%u,\"observed\":%lu,\"count\":%lu,\"reference\":",
        referenceStatus(r.state), unsigned(r.stage), kStageNames[r.stage], unsigned(r.dlpf),
        calibrationStatus(r.calibration), r.settings.seconds, static_cast<unsigned long>(r.observed),
        static_cast<unsigned long>(s.referenceAxes[0].count));
  j.angles(r.settings.angles);
  j.add(",\"totalInferred\":"); j.flag(r.settings.totalInferred);
  j.add(",\"accelConfirmed\":"); j.flag(r.accelConfirmed);
  j.add(",\"gyroConfirmed\":"); j.flag(r.gyroConfirmed);
  j.add(",\"measurementValid\":"); j.flag(s.referenceAxes[0].count > 0);
  j.add(",\"startUs\":%lld,\"recordFromUs\":%lld,\"endUs\":%lld,\"elapsed\":",
        static_cast<long long>(r.startUs), static_cast<long long>(r.recordFromUs),
        static_cast<long long>(r.endUs));
  const int64_t until = r.endUs ? r.endUs : s.sample.timeUs;
  j.number(r.recordFromUs && until > r.recordFromUs ? (until - r.recordFromUs) * 1e-6 : 0);
  j.add(",\"metrics\":[");
  for (uint8_t i = 0; i < 3; ++i) {
    if (i) j.add(",");
    const StatsView& a = s.referenceAxes[i];
    j.numbers(a.mae, a.rmse, a.sd, a.peakToPeak);
  }
  j.add("]}}");
  if (j.ok()) server_.send(200, "application/json", payload_);
  else server_.send(500, "application/json", "{\"status\":\"Snapshot too large\"}");
}

void WebDashboard::control() {
  if (server_.header(kControlHeader) != "1") {
    server_.send(403, "application/json", "{\"id\":null,\"status\":\"rejected\",\"reason\":\"Control header missing\"}");
    return;
  }
  const String action = server_.arg("plain");
  Command command{};
  if (action == "baseline") command.action = Action::Baseline;
  else if (action == "clear") command.action = Action::ClearBaseline;
  else if (action == "calibrate") command.action = Action::Calibrate;
  else if (action == "cancel") command.action = Action::CancelCalibration;
  else if (action == "reference-stop") command.action = Action::CancelReference;
  else if (action == "reference-reset") command.action = Action::ResetReference;
  else if (action.startsWith("reference-start ")) {
    command.action = Action::StartReference;
    char total[32], extra;
    auto& ref = command.reference;
    const int fields = sscanf(action.c_str(), "reference-start %f %f %u %31s %c",
                              &ref.angles.roll, &ref.angles.pitch, &ref.seconds, total, &extra);
    bool valid = fields == 4;
    if (valid && strcmp(total, "auto")) {
      ref.totalInferred = false;
      char* end;
      ref.angles.tilt = strtof(total, &end);
      valid = end != total && !*end;
    }
    if (!valid || !validateReference(ref)) {
      server_.send(400, "application/json", "{\"id\":null,\"status\":\"rejected\","
                   "\"reason\":\"Enter roll and pitch within ±75°, and a consistent total tilt\"}");
      return;
    }
  } else if (action == "dlpf-off" || action == "dlpf-on") {
    command.action = Action::Dlpf;
    command.argument = action == "dlpf-on" ? config::kDlpf : 0;
  } else if (action.length() == 6 && action.startsWith("mode:") &&
             action[5] >= '0' && action[5] < '0' + imu::StageCount) {
    command.action = Action::Select;
    command.argument = action[5] - '0';
  } else {
    server_.send(400, "application/json", "{\"id\":null,\"status\":\"rejected\",\"reason\":\"Unknown action\"}");
    return;
  }
  const uint32_t ticket = runtime_.submit(command);
  if (!ticket) {
    server_.send(503, "application/json", "{\"id\":null,\"status\":\"rejected\",\"reason\":\"Command queue unavailable\"}");
    return;
  }
  char response[112];
  snprintf(response, sizeof(response), "{\"id\":%lu,\"status\":\"queued\",\"reason\":\"Awaiting sampling task\"}",
           static_cast<unsigned long>(ticket));
  server_.send(202, "application/json", response);
}

void WebDashboard::commandReceipt() {
  server_.sendHeader("Cache-Control", "no-store");
  const String raw = server_.arg("id");
  char* end;
  const unsigned long long number = strtoull(raw.c_str(), &end, 10);
  if (!raw.length() || !number || *end || number > UINT32_MAX) {
    server_.send(400, "application/json", "{\"id\":null,\"status\":\"rejected\",\"reason\":\"Invalid command ID\"}");
    return;
  }
  const uint32_t ticket = number;
  Json j(payload_, sizeof(payload_));
  if (!runtime_.snapshot(data_) || data_.commands[ticket % Telemetry::kReceipts].id != ticket) {
    const uint32_t delta = data_.commandTicket - ticket;
    const bool expired = delta >= Telemetry::kReceipts && delta < UINT32_MAX / 2;
    j.add("{\"id\":%lu,\"status\":\"%s\",\"reason\":\"%s\"}", static_cast<unsigned long>(ticket),
          expired ? "expired" : "queued", expired ? "Result expired" : "Awaiting sampling task");
    server_.send(expired ? 404 : 202, "application/json", payload_);
    return;
  }
  const auto& receipt = data_.commands[ticket % Telemetry::kReceipts];
  const bool applied = receipt.reason == CommandReason::Applied;
  j.add("{\"id\":%lu,\"status\":\"%s\",\"reason\":\"%s\",\"result\":{\"mode\":%u,\"dlpf\":%u,"
        "\"calibration\":\"%s\",\"reference\":\"%s\",\"baseline\":",
        static_cast<unsigned long>(ticket), applied ? "applied" : "rejected", commandReason(receipt.reason),
        unsigned(receipt.stage), unsigned(receipt.dlpf), calibrationStatus(receipt.calibration),
        referenceStatus(receipt.reference));
  j.flag(receipt.baseline);
  j.add("}}");
  server_.send(200, "application/json", payload_);
}

} // namespace monitor
