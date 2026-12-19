# SensorCalibration

Gyro calibration collects 2,000 stationary samples. The 120-second timeout starts with the first valid frame. Short missing observations are discarded and counted by cause. The first 50 samples verify stability. Later windows check both local and cumulative statistics. Bias magnitude, reading variation, gravity norm, and a change in gravity direction are separate checks. The ±25 °/s per-axis bias limit is a sanity check. Keep the six-axis IMU stationary in a fixture because constant yaw can resemble static bias.

The NVS record includes a version and CRC. At boot the monitor loads verified accelerometer offsets and scales and retains the previous gyro bias and temperature as unconfirmed until fresh calibration. `ACC LEVEL` needs a verified fixture and a reference vector in sensor coordinates. It preserves the current scale. Perform six-face calibration independently and enter the coefficients with `ACC`. The pipeline manages baselines.
