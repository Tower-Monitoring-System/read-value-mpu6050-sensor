#include "WiFiManager.h"
#include <WiFi.h>
#include <esp_random.h>
#include "../Config.h"

namespace monitor {

bool startAccessPoint() {
  const IPAddress ip(config::kApAddress[0], config::kApAddress[1],
                     config::kApAddress[2], config::kApAddress[3]);
  if (!WiFi.mode(WIFI_AP) || !WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0))) return false;

  char generated[21]{};
  const char* password = config::kApPassword;
  if (!password[0]) {
    constexpr char alphabet[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
    for (size_t i = 0; i < sizeof(generated) - 1; ++i) generated[i] = alphabet[esp_random() & 31u];
    password = generated;
  }
  if (!WiFi.softAP(config::kApSsid, password, config::kApChannel, false, config::kApMaxClients)) {
    return false;
  }
  Serial.printf("AP %s | http://%u.%u.%u.%u\n", config::kApSsid, ip[0], ip[1], ip[2], ip[3]);
  if (generated[0]) Serial.printf("AP password for this boot: %s\n", generated);
  return true;
}

} // namespace monitor
