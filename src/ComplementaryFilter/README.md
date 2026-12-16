# Complementary Filter

## Overview

Fuses accelerometer-derived angles with integrated gyroscope rates for roll and pitch.

## Operating principle

For each axis: θ[k] = α × (θ[k−1] + ω[k] × Δt) + (1−α) × θacc[k]. Initialize from the calibrated accelerometer angle and maintain independent states for both axes.

## Configuration

Proposed initial α = 0.98; sampling rate = 50 Hz; Δt = 0.02 s. Use measured elapsed time.

## Module structure

- `ComplementaryFilter.h`: intended public declarations and configuration interface.
- `ComplementaryFilter.cpp`: intended implementation.

## Validation and limitations

Use consistent axis signs and units. Sustained linear acceleration can bias the gravity-based angle.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
