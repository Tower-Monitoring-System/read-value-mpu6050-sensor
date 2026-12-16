#include "WiFiManager.h"
#include <Preferences.h>
#include <WiFi.h>
#include <esp_random.h>
#include <string.h>
#include "../Config.h"

namespace monitor {
namespace {

constexpr char kNamespace[] = "monitor-wifi", kSettings[] = "ap-v1";
struct AccessPointSettings {
  char ssid[kApSsidMaxBytes + 1]{};
  char password[kApPasswordMaxBytes + 1]{};
};

bool loadAccessPoint(AccessPointSettings& settings) {
  Preferences preferences;
  return preferences.begin(kNamespace, true) &&
         preferences.getBytesLength(kSettings) == sizeof(settings) &&
         preferences.getBytes(kSettings, &settings, sizeof(settings)) == sizeof(settings) &&
         memchr(settings.ssid, '\0', sizeof(settings.ssid)) &&
         memchr(settings.password, '\0', sizeof(settings.password)) &&
         validApSsid(settings.ssid) && validApPassword(settings.password);
}

} // namespace

bool validApSsid(const char* ssid) {
  const size_t length = strlen(ssid);
  if (length < 1 || length > kApSsidMaxBytes) return false;
  for (size_t i = 0; i < length; ++i) {
    const auto c = static_cast<unsigned char>(ssid[i]);
    if (c < 0x20 || c == 0x7f) return false;
  }
  return true;
}

bool validApPassword(const char* password) {
  const size_t length = strlen(password);
  if (length < 8 || length > kApPasswordMaxBytes) return false;
  for (size_t i = 0; i < length; ++i) {
    const auto c = static_cast<unsigned char>(password[i]);
    if (c < 0x20 || c > 0x7e) return false;
  }
  return true;
}

bool saveAccessPoint(const char* ssid, const char* password) {
  if (!validApSsid(ssid) || !validApPassword(password)) return false;
  AccessPointSettings settings;
  memcpy(settings.ssid, ssid, strlen(ssid));
  memcpy(settings.password, password, strlen(password));
  Preferences preferences;
  return preferences.begin(kNamespace) &&
         preferences.putBytes(kSettings, &settings, sizeof(settings)) == sizeof(settings);
}

bool clearAccessPoint() {
  Preferences preferences;
  return preferences.begin(kNamespace) &&
         (!preferences.isKey(kSettings) || preferences.remove(kSettings));
}

bool startAccessPoint() {
  const IPAddress ip(config::kApAddress[0], config::kApAddress[1],
                     config::kApAddress[2], config::kApAddress[3]);
  WiFi.persistent(false);
  if (!WiFi.mode(WIFI_AP) || !WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0))) return false;

  AccessPointSettings saved;
  const bool hasSaved = loadAccessPoint(saved);
  const char* ssid = hasSaved ? saved.ssid : config::kApSsid;
  char generated[21]{};
  const char* password = hasSaved ? saved.password : config::kApPassword;
  if (!validApPassword(password)) {
    if (password[0]) Serial.println("Invalid configured password; generating a temporary password");
    constexpr char alphabet[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
    for (size_t i = 0; i < sizeof(generated) - 1; ++i) generated[i] = alphabet[esp_random() & 31u];
    password = generated;
  }
  if (!WiFi.softAP(ssid, password, config::kApChannel, false, config::kApMaxClients)) {
    return false;
  }
  Serial.printf("AP %s | http://%u.%u.%u.%u\n", ssid, ip[0], ip[1], ip[2], ip[3]);
  if (generated[0]) Serial.printf("AP password for this boot: %s\n", generated);
  return true;
}

} // namespace monitor
