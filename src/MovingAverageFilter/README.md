# Moving Average Filter

## Overview

Reduces residual fluctuations and transient false alarms.

## Operating principle

Maintain a rolling buffer and running sum. Output the arithmetic mean of the latest valid samples. Use independent buffers for spatial tilt and each axis when evaluating axis-specific alerts.

## Configuration

N = 10 samples (paper). At 50 Hz the window spans approximately 0.2 s.

## Module structure

- `MovingAverageFilter.h`: intended public declarations and configuration interface.
- `MovingAverageFilter.cpp`: intended implementation.

## Validation and limitations

Handle startup using the actual valid sample count. Larger windows increase response delay.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
