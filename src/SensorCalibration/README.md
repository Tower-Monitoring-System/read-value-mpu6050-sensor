# Sensor Calibration

## Overview

Compensates systematic accelerometer and gyroscope offsets.

## Operating principle

Estimate gyroscope bias from stationary samples. Determine accelerometer offsets using known reference orientations; preserve the gravity vector. Store installation baseline separately from sensor calibration.

## Configuration

Reference temperature: 25 °C (paper); proposed initial stationary sample count: 2000.

## Module structure

- `SensorCalibration.h`: intended public declarations and configuration interface.
- `SensorCalibration.cpp`: intended implementation.

## Validation and limitations

Do not assume an arbitrary mounting orientation is level. Validate calibration against a known angle reference.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
