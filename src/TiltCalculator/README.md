# Tilt Calculator

## Overview

Computes roll, pitch and resultant inclination from calibrated measurements.

## Operating principle

For a conventional upright sensor frame, roll = atan2(Ay, Az), pitch = atan2(−Ax, sqrt(Ay² + Az²)). Convert radians to degrees. A proposed spatial tilt formula for filtered roll and pitch is acos(clamp(cos(roll) × cos(pitch), −1, 1)), using radians internally.

## Configuration

Output units: degrees. Define mounting orientation and axis conventions explicitly.

## Module structure

- `TiltCalculator.h`: intended public declarations and configuration interface.
- `TiltCalculator.cpp`: intended implementation.

## Validation and limitations

Spatial tilt is not yaw. For arbitrary mounting, use a reference gravity vector to calculate relative angular displacement. Verify the exact manuscript equation before claiming reproduction.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
