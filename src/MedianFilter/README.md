# Median Filter

## Overview

Optionally rejects isolated impulsive outliers before sensor fusion.

## Operating principle

Maintain a small sliding window and return its median. Use independent state for each filtered signal.

## Configuration

Proposed initial window: 5 samples; disabled in the paper-reproduction baseline.

## Module structure

- `MedianFilter.h`: intended public declarations and configuration interface.
- `MedianFilter.cpp`: intended implementation.

## Validation and limitations

Do not use it to suppress sustained genuine tilt changes. Compare response delay and noise reduction before enabling.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
