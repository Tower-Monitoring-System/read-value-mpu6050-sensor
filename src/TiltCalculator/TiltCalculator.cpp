#include "TiltCalculator.h"

namespace imu {
namespace tilt {
namespace {
constexpr float kDegreesPerRadian = 57.29577951308232f;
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
  return {-sinf(pitch), sinf(roll) * cosf(pitch), cosf(roll) * cosf(pitch)};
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
