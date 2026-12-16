# Temperature Compensation

## Overview

Optionally compensates temperature-dependent sensor bias.

## Operating principle

Collect stationary reference data at multiple temperatures, fit per-axis bias models and subtract the estimated bias before sensor fusion.

## Configuration

Coefficients must be obtained experimentally for each sensor. Disabled until characterized.

## Module structure

- `TemperatureCompensation.h`: intended public declarations and configuration interface.
- `TemperatureCompensation.cpp`: intended implementation.

## Validation and limitations

Do not invent compensation coefficients. The MPU6050 internal temperature is not necessarily ambient temperature.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
