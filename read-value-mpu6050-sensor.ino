#include <Arduino.h>
#include "src/Config.h"
#include "src/MonitorRuntime/MonitorRuntime.h"
#include "src/MonitorRuntime/SerialConsole.h"
#include "src/WiFiManager/WiFiManager.h"
#include "src/WebDashboard/WebDashboard.h"

namespace {
monitor::MonitorRuntime runtime;
monitor::SerialConsole console(runtime);
monitor::WebDashboard dashboard(runtime);
bool dashboardReady = false;
}

void setup() {
  Serial.begin(config::kBaud);
  console.begin();
  if (!runtime.begin()) Serial.println("Sampling task creation failed");
  dashboardReady = monitor::startAccessPoint();
  if (dashboardReady) dashboard.begin();
  else Serial.println("Wi-Fi access point failed to start");
}

void loop() {
  if (dashboardReady) dashboard.poll();
  runtime.serviceStorage();
  console.poll();
  vTaskDelay(1);
}
