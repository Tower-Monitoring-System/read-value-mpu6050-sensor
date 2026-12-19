# TiltCalculator

`fromGravity()` uses roll = atan2(Ay, Az), pitch = atan2(−Ax, hypot(Ay, Az)), and spatial tilt = atan2(hypot(Ax, Ay), Az). Structural +Z defines vertical and the API uses degrees. Roll is undefined along the X axis. Zero or nonfinite directions produce invalid angles.

`gravityVector()` reconstructs a direction from roll and pitch, including at pitch ±90° where direction depends only on the sign of pitch. `fromGravity()` returns NaN for roll when the unit vector's YZ projection is at most 0.0001. Pitch and Z remain finite. `separation()` uses double precision for `atan2(|g₀ × g|, g₀ · g)` across 0–180°. Relative tilt applies it to the selected stage's current and baseline vectors.

`rotateGravity()` applies the incremental gyro quaternion. `blendDirections()` moves along the shortest arc. For opposite vectors, interpolation uses a perpendicular axis to progress toward the measurement.

`paperAxes()` returns the two accelerometer-component angles described in equations (4) and (5) of the paper. The result's roll and pitch fields contain the paper's X and Y angles.
