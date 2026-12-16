#pragma once

namespace monitor {
constexpr unsigned kApSsidMaxBytes = 32, kApPasswordMaxBytes = 63;
bool validApSsid(const char* ssid);
bool validApPassword(const char* password);
bool saveAccessPoint(const char* ssid, const char* password);
bool clearAccessPoint();
bool startAccessPoint();
} // namespace monitor
