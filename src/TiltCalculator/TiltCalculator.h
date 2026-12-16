#pragma once
#include "../ImuTypes.h"

namespace imu {
namespace tilt {

Angles fromGravity(Vec3 gravity);
Angles paperAxes(Vec3 gravity);
Angles fromAxes(float roll, float pitch);
Vec3 eulerRates(float roll, float pitch, Vec3 bodyRate);
Vec3 gravityVector(Angles angles);
float separation(Vec3 reference, Vec3 measured);
float wrap180(float degrees);

} // namespace tilt
} // namespace imu
