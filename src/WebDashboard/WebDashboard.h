#pragma once
#include <WebServer.h>
#include "../MonitorRuntime/MonitorRuntime.h"

namespace monitor {

class WebDashboard {
 public:
  explicit WebDashboard(MonitorRuntime& runtime) : runtime_(runtime) {}
  void begin();
  void poll() { server_.handleClient(); }

 private:
  void snapshot();
  void control();
  void commandReceipt();
  MonitorRuntime& runtime_;
  WebServer server_{80};
  Telemetry data_;
  char payload_[6800]{};
};

} // namespace monitor
