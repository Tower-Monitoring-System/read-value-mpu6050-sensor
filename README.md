# MPU6050 Inclination Monitoring

ESP32-based structural inclination measurement and filter evaluation.

## Processing pipeline

MPU6050 → calibration → complementary filter → spatial tilt → scalar Kalman filter → moving average. Optional median filtering and temperature compensation must be evaluated separately.

## Modules

- [MPU6050Driver](src/MPU6050Driver/README.md): Acquires three-axis acceleration, angular velocity and sensor temperature over I2C.
- [SensorCalibration](src/SensorCalibration/README.md): Compensates systematic accelerometer and gyroscope offsets.
- [ComplementaryFilter](src/ComplementaryFilter/README.md): Fuses accelerometer-derived angles with integrated gyroscope rates for roll and pitch.
- [KalmanFilter](src/KalmanFilter/README.md): Smooths the spatial inclination estimate after complementary filtering.
- [MovingAverageFilter](src/MovingAverageFilter/README.md): Reduces residual fluctuations and transient false alarms.
- [MedianFilter](src/MedianFilter/README.md): Optionally rejects isolated impulsive outliers before sensor fusion.
- [TemperatureCompensation](src/TemperatureCompensation/README.md): Optionally compensates temperature-dependent sensor bias.
- [TiltCalculator](src/TiltCalculator/README.md): Computes roll, pitch and resultant inclination from calibrated measurements.
- [SignalStatistics](src/SignalStatistics/README.md): Quantifies noise, stability and accuracy at each processing stage.

## Reference

Design of an IoT system for monitoring and early warning of tilt in high voltage electrical equipment, CTUJoISD revised manuscript, 04-11-26, sections 2.3.3, 2.3.4, 3.2 and 3.5.

## Reproducibility

The manuscript reports Q = 0.001, R = 0.03 and N = 10. Other initial settings are engineering proposals where not verified from the manuscript equations. Report actual settings and measured performance.

# Project Structure

```
read-value-mpu6050-sensor/
├── src/
│   ├── ComplementaryFilter/
│   │   ├── ComplementaryFilter.cpp
│   │   ├── ComplementaryFilter.h
│   │   └── README.md
│   ├── KalmanFilter/
│   │   ├── KalmanFilter.cpp
│   │   ├── KalmanFilter.h
│   │   └── README.md
│   ├── MedianFilter/
│   │   ├── MedianFilter.cpp
│   │   ├── MedianFilter.h
│   │   └── README.md
│   ├── MovingAverageFilter/
│   │   ├── MovingAverageFilter.cpp
│   │   ├── MovingAverageFilter.h
│   │   └── README.md
│   ├── MPU6050Driver/
│   │   ├── MPU6050Driver.cpp
│   │   ├── MPU6050Driver.h
│   │   └── README.md
│   ├── SensorCalibration/
│   │   ├── SensorCalibration.cpp
│   │   ├── SensorCalibration.h
│   │   └── README.md
│   ├── SignalStatistics/
│   │   ├── SignalStatistics.cpp
│   │   ├── SignalStatistics.h
│   │   └── README.md
│   ├── TemperatureCompensation/
│   │   ├── TemperatureCompensation.cpp
│   │   ├── TemperatureCompensation.h
│   │   └── README.md
│   ├── TiltCalculator/
│   │   ├── TiltCalculator.cpp
│   │   ├── TiltCalculator.h
│   │   └── README.md
│   └── Config.h
├── read-value-mpu6050-sensor.ino
└── README.md
```
