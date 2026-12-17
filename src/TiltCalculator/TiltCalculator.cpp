#include "TiltCalculator.h"

namespace imu {
namespace tilt {
namespace {
constexpr float kDegreesPerRadian = 57.29577951308232f;
}

bool Mounting::valid() const {
  const int a = x < 0 ? -x : x, b = y < 0 ? -y : y, c = z < 0 ? -z : z;
  if (a < 1 || a > 3 || b < 1 || b > 3 || c < 1 || c > 3 || a == b || a == c || b == c)
    return false;
  return (a - b) * (b - c) * (c - a) * x * y * z > 0;
}

Vec3 Mounting::apply(Vec3 sensor) const {
  const float values[] = {sensor.x, sensor.y, sensor.z};
  const auto axis = [&values](int index) {
    if (!index || index > 3 || index < -3) return float(NAN);
    return index > 0 ? values[index - 1] : -values[-index - 1];
  };
  return {axis(x), axis(y), axis(z)};
}

Vec3 Mounting::verticalInSensorFrame() const {
  if (!valid()) return {NAN, NAN, NAN};
  float values[3]{};
  if (z > 0) values[z - 1] = 1;
  else values[-z - 1] = -1;
  return {values[0], values[1], values[2]};
}

Angles fromGravity(Vec3 g) {
  const float length = magnitude(g);
  if (!finite(g) || !isfinite(length) || length < 1e-6f) return {};
  const float yz = hypotf(g.y, g.z);
  return {yz > length * 1e-6f ? atan2f(g.y, g.z) * kDegreesPerRadian : NAN,
          atan2f(-g.x, yz) * kDegreesPerRadian,
          atan2f(hypotf(g.x, g.y), g.z) * kDegreesPerRadian};
}

Angles paperAxes(Vec3 g) {
  const Angles a = fromGravity(g);
  if (!isfinite(a.tilt)) return {};
  return {-a.pitch, atan2f(g.y, hypotf(g.x, g.z)) * kDegreesPerRadian, a.tilt};
}

Vec3 gravityVector(Angles angles) {
  const float roll = angles.roll / kDegreesPerRadian;
  const float pitch = angles.pitch / kDegreesPerRadian;
  const float cosPitch = cosf(pitch);
  return {-sinf(pitch), sinf(roll) * cosPitch, cosf(roll) * cosPitch};
}

Vec3 eulerRates(float roll, float pitch, Vec3 rate) {
  const float phi = roll / kDegreesPerRadian, theta = pitch / kDegreesPerRadian;
  const float cosine = cosf(theta);
  if (!finite(rate) || !isfinite(phi) || !isfinite(cosine) || fabsf(cosine) < 1e-4f)
    return {NAN, NAN, NAN};
  const float s = sinf(phi), c = cosf(phi);
  const float transverse = s * rate.y + c * rate.z;
  return {rate.x + sinf(theta) / cosine * transverse,
          c * rate.y - s * rate.z, transverse / cosine};
}

Angles fromAxes(float roll, float pitch) {
  const Vec3 g = gravityVector({roll, pitch, NAN});
  return {roll, pitch, atan2f(hypotf(g.x, g.y), g.z) * kDegreesPerRadian};
}

float separation(Vec3 reference, Vec3 measured) {
  if (!finite(reference) || !finite(measured) ||
      magnitude(reference) < 1e-6f || magnitude(measured) < 1e-6f) return NAN;
  const double ax = reference.x, ay = reference.y, az = reference.z;
  const double bx = measured.x, by = measured.y, bz = measured.z;
  const double x = ay * bz - az * by, y = az * bx - ax * bz, z = ax * by - ay * bx;
  return static_cast<float>(atan2(sqrt(x*x + y*y + z*z), ax*bx + ay*by + az*bz) *
                            kDegreesPerRadian);
}

float wrap180(float degrees) {
  return isfinite(degrees) ? remainderf(degrees, 360.0f) : NAN;
}

} // namespace tilt
} // namespace imu
