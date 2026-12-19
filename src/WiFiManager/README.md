# WiFiManager

`startAccessPoint()` uses the SSID and password saved in NVS, with `Config.h` as the default. Config also supplies the channel, static IP, and maximum client count. If the settings are unsaved and the configured password is blank, the ESP32 generates a 20-character password at boot and prints it to Serial.

At 115200 baud, use the `WIFI` Serial command to enter the SSID and password on separate lines. `saveAccessPoint()` writes both in one record in the `monitor-wifi` namespace. `WIFI RESET` clears that record. Press **EN/RESET** to apply the change.
