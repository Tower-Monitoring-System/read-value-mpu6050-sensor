#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// ESP32-WROOM-32 | MPU6050 | no external library / no OLED
constexpr uint8_t SDA_PIN = 21, SCL_PIN = 22, MPU_ADDR = 0x68;
constexpr uint32_t SAMPLE_MS = 20;       // Host: 50 Hz
constexpr uint32_t TEST_MS = 60000;      // 60 s per reference pose
constexpr uint32_t SETTLE_MS = 5000;     // settle after command
constexpr uint32_t DRIFT_MS = 10000;     // first / last 10 s
constexpr float DEG = 57.2957795131f;

// Welford statistics: numerical stability without storing samples.
struct Stats {
  uint32_t n = 0;
  double mean = 0, m2 = 0, lo = 0, hi = 0;
  void add(double x) {
    if (!n) lo = hi = x;
    if (x < lo) lo = x;
    if (x > hi) hi = x;
    ++n;
    double d = x - mean;
    mean += d / n;
    m2 += d * (x - mean);
  }
  double sd() const { return n > 1 ? sqrt(fmax(0.0, m2 / (n - 1))) : 0; }
  double pp() const { return hi - lo; }
};

enum Field { AX, AY, AZ, GX, GY, GZ, ROLL, PITCH, NORM, TEMP, COUNT };
const char* const names[COUNT] = {"AX(g)", "AY(g)", "AZ(g)", "GX(d/s)", "GY(d/s)", "GZ(d/s)", "Roll(deg)", "Pitch(deg)", "|A|(g)", "Temp(C)"};
struct Reading { float v[COUNT]; };
Stats all[COUNT], first[2], last[2], avg1s[2];
Stats window[2];
uint32_t phaseStart = 0, testStart = 0, lastSample = 0, lastPrint = 0, windowIndex = 0;
uint32_t errors = 0, missed = 0, valid = 0, discardedWindows = 0;
float refRoll = 0, refPitch = 0;
enum Mode { IDLE, SETTLING, TESTING };
Mode mode = IDLE;
bool ready = false;
char command[80];
size_t commandLen = 0;
bool commandOverflow = false;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool readRegs(uint8_t reg, uint8_t* data, uint8_t count) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, count) != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (uint8_t i = 0; i < count; ++i) {
    int b = Wire.read();
    if (b < 0) return false;
    data[i] = (uint8_t)b;
  }
  return true;
}
int16_t raw16(const uint8_t* p) {
  return (int16_t)((uint16_t(p[0]) << 8) | p[1]);
}
bool initMPU() {
  uint8_t id = 0;
  if (!readRegs(0x75, &id, 1) || id != 0x68) return false;
  if (!writeReg(0x6B, 0x01)) return false;
  delay(100);
  if (!(writeReg(0x6C, 0x00) && writeReg(0x1A, 0x04) &&
        writeReg(0x19, 0x09) && writeReg(0x1B, 0x00) &&
        writeReg(0x1C, 0x00) && writeReg(0x38, 0x00))) return false;
  // Verify actual configuration; no offset writes or auto-calibration.
  uint8_t cfg[4];
  return readRegs(0x19, cfg, 4) && cfg[0] == 0x09 &&
         cfg[1] == 0x04 && cfg[2] == 0 && cfg[3] == 0;
}
bool getReading(Reading& r) {
  uint8_t b[14];
  if (!readRegs(0x3B, b, sizeof(b))) return false;
  r.v[AX] = raw16(b) / 16384.0f;
  r.v[AY] = raw16(b + 2) / 16384.0f;
  r.v[AZ] = raw16(b + 4) / 16384.0f;
  r.v[TEMP] = raw16(b + 6) / 340.0f + 36.53f;
  r.v[GX] = raw16(b + 8) / 131.0f;
  r.v[GY] = raw16(b + 10) / 131.0f;
  r.v[GZ] = raw16(b + 12) / 131.0f;
  float x = r.v[AX], y = r.v[AY], z = r.v[AZ];
  r.v[NORM] = sqrtf(x*x + y*y + z*z);
  // Valid for a stationary pose, with +Z up and reference angles +/-75 deg.
  r.v[ROLL] = atan2f(y, z) * DEG;
  r.v[PITCH] = atan2f(-x, sqrtf(y*y + z*z)) * DEG;
  return true;
}
void menu() {
  Serial.println("\nCommands (newline):");
  Serial.println("  0             : level test (Roll=0, Pitch=0)");
  Serial.println("  T 0.5 0       : known +0.5 deg Roll, zero Pitch");
  Serial.println("  T -30 0       : known -30 deg Roll, zero Pitch");
  Serial.println("  T 0 30        : zero Roll, known +30 deg Pitch");
  Serial.println("  T R P         : known Roll/Pitch, each within +/-75 deg");
  Serial.println("  X             : cancel | H : help | I : re-init when idle");
  Serial.println("Keep still; +Z points up when level. No automatic zeroing.");
}
void startTest(float r, float p) {
  if (!ready) { Serial.println("Sensor not ready; check wiring and send I."); return; }
  if (mode != IDLE) { Serial.println("Test active; send X to cancel."); return; }
  refRoll = r; refPitch = p;
  for (auto& s : all) s = Stats{};
  for (int i = 0; i < 2; ++i) first[i] = last[i] = avg1s[i] = window[i] = Stats{};
  errors = missed = valid = discardedWindows = windowIndex = 0;
  phaseStart = millis(); mode = SETTLING;
  Serial.printf("\nReference Roll=%.3f, Pitch=%.3f deg. Hold still. Settling 5 s, test 60 s.\n", r, p);
}
void processCommand(const char* c) {
  if (!strcmp(c, "0")) startTest(0, 0);
  else if (!strcmp(c, "H") || !strcmp(c, "h")) menu();
  else if (!strcmp(c, "X") || !strcmp(c, "x")) { mode = IDLE; Serial.println("Test cancelled."); }
  else if (!strcmp(c, "I") || !strcmp(c, "i")) {
    if (mode != IDLE) { Serial.println("Cancel the active test first."); return; }
    ready = initMPU(); Serial.println(ready ? "MPU6050 OK" : "MPU6050 init FAILED");
  } else if (c[0] == 'T' || c[0] == 't') {
    float r, p; char extra;
    if (sscanf(c + 1, "%f %f %c", &r, &p, &extra) != 2 ||
        !isfinite(r) || !isfinite(p) || fabsf(r) > 75 || fabsf(p) > 75) {
      Serial.println("Invalid command. Example: T 0.5 0"); return;
    }
    startTest(r, p);
  } else if (*c) Serial.println("Unknown command. Send H for help.");
}
void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (commandOverflow) Serial.println("Command too long.");
      else if (commandLen) { command[commandLen] = '\0'; processCommand(command); }
      commandLen = 0; commandOverflow = false;
    } else if (commandLen < sizeof(command) - 1 && !commandOverflow) command[commandLen++] = c;
    else commandOverflow = true;
  }
}
void closeWindow() {
  // Accept 1-second blocks with >=90% of the expected 50 readings.
  if (window[0].n >= 45) for (int i = 0; i < 2; ++i) avg1s[i].add(window[i].mean);
  else ++discardedWindows;
  window[0] = window[1] = Stats{};
}
void report() {
  Serial.println("\n========== MPU6050 ACCURACY TEST ==========");
  Serial.printf("Valid samples: %lu | I2C errors: %lu | Missed slots: %lu\n", (unsigned long)valid, (unsigned long)errors, (unsigned long)missed);
  Serial.printf("1s blocks accepted: %lu | discarded: %lu\n", (unsigned long)avg1s[0].n, (unsigned long)discardedWindows);
  if (valid < 2) { Serial.println("INVALID: insufficient data."); return; }
  Serial.println("Field         Mean          SD           Min          Max          P-P");
  for (int i = 0; i < COUNT; ++i) {
    Stats& s = all[i];
    Serial.printf("%-12s %11.5f %11.5f %11.5f %11.5f %11.5f\n", names[i], s.mean, s.sd(), s.lo, s.hi, s.pp());
  }
  Serial.printf("Gravity magnitude error from 1g: %+.5f g\n", all[NORM].mean - 1.0);
  Serial.printf("Temperature change range: %.3f C\n", all[TEMP].pp());
  double expected[3] = {-sin(refPitch / DEG), sin(refRoll / DEG)*cos(refPitch / DEG), cos(refRoll / DEG)*cos(refPitch / DEG)};
  Serial.printf("Accel error vs pose (g): X=%+.5f Y=%+.5f Z=%+.5f\n", all[AX].mean-expected[0], all[AY].mean-expected[1], all[AZ].mean-expected[2]);
  const float ref[2] = {refRoll, refPitch};
  bool sufficient = valid >= 2700 && first[0].n >= 450 && last[0].n >= 450 && avg1s[0].n >= 54;
  bool angleOK = sufficient;
  bool gyroOK = true;
  for (int i = 0; i < 2; ++i) {
    Stats& s = all[ROLL+i];
    double bias = s.mean - ref[i];
    Serial.printf("\n%s: reference=%.3f measured=%.4f error=%+.4f deg\n", names[ROLL+i], ref[i], s.mean, bias);
    if (avg1s[i].n > 1) Serial.printf("  SD of 1s means: %.4f deg\n", avg1s[i].sd());
    if (first[i].n && last[i].n) Serial.printf("  Last 10s - first 10s: %+.4f deg\n", last[i].mean-first[i].mean);
    if (sufficient && (fabs(bias) > 0.10 || avg1s[i].sd() > 0.05 || fabs(last[i].mean-first[i].mean) > 0.10)) angleOK = false;
  }
  for (int i = GX; i <= GZ; ++i) if (fabs(all[i].mean) > 1.0) gyroOK = false;
  Serial.println("\nScreening targets (project examples, not manufacturer limits):");
  Serial.println("Angle |error| <= 0.10 deg; SD(1s) <= 0.05 deg; |drift| <= 0.10 deg.");
  Serial.println("Stationary gyro mean within +/-1 deg/s; no I2C errors.");
  Serial.printf("Angle screening: %s\n", !sufficient ? "INSUFFICIENT DATA" : (angleOK ? "MEETS TARGET" : "OUTSIDE TARGET"));
  Serial.printf("Gyro screening: %s\n", gyroOK ? "MEETS TARGET" : "OUTSIDE TARGET (offset may need calibration)");
  Serial.printf("I2C screening: %s\n", errors == 0 ? "NO ERRORS OBSERVED" : "ERRORS OBSERVED");
  Serial.println("Only meaningful if reference angle is independently verified and sensor stayed still.");
  Serial.println("INT pin and latent damage are NOT tested. Repeat at multiple angles / temperatures.");
  Serial.println("===========================================\nSend 0 or T R P for another test.");
}
void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(50);
  ready = initMPU();
  Serial.println(ready ? "MPU6050 connected. SDA=21 SCL=22." : "MPU6050 init FAILED. Check wiring, then send I.");
  menu();
}
void loop() {
  handleSerial();
  uint32_t now = millis();
  if (mode == SETTLING && now - phaseStart >= SETTLE_MS) {
    mode = TESTING; testStart = lastSample = lastPrint = now;
    Serial.println("Sampling started. Do not move the sensor.");
  }
  if (mode == TESTING) {
    uint32_t elapsed = now - testStart;
    if (elapsed >= TEST_MS) {
      while (windowIndex < TEST_MS / 1000) { closeWindow(); ++windowIndex; }
      mode = IDLE; report(); return;
    }
    while (elapsed / 1000 > windowIndex) { closeWindow(); ++windowIndex; }
    uint32_t slots = (now - lastSample) / SAMPLE_MS;
    if (!slots) return;
    lastSample += slots * SAMPLE_MS;
    missed += slots - 1;
    Reading r;
    if (!getReading(r)) { ++errors; return; }
    ++valid;
    for (int i = 0; i < COUNT; ++i) all[i].add(r.v[i]);
    for (int i = 0; i < 2; ++i) {
      double a = r.v[ROLL+i]; window[i].add(a);
      if (elapsed < DRIFT_MS) first[i].add(a);
      if (elapsed >= TEST_MS - DRIFT_MS) last[i].add(a);
    }
    if (now - lastPrint >= 5000) {
      lastPrint = now;
      Serial.printf("%lus/60 | n=%lu | Roll=%.3f Pitch=%.3f | errors=%lu\n", (unsigned long)(elapsed/1000), (unsigned long)valid, r.v[ROLL], r.v[PITCH], (unsigned long)errors);
    }
  } else if (mode == IDLE && ready && now - lastPrint >= 1000) {
    lastPrint = now;
    Reading r;
    if (getReading(r)) Serial.printf("LIVE | Roll=%.3f Pitch=%.3f | A=%.4f g | T=%.2f C\n", r.v[ROLL], r.v[PITCH], r.v[NORM], r.v[TEMP]);
    else Serial.println("LIVE: I2C read failed.");
  }
}
