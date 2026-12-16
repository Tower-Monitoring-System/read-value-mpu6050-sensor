# Signal Statistics

## Overview

Quantifies noise, stability and accuracy at each processing stage.

## Operating principle

Compute mean, standard deviation, minimum, maximum and peak-to-peak range. Use reference angles to compute MAE and RMSE. Record timestamps and compare stages using the same samples.

## Configuration

Suggested tests: stationary recording, known-angle steps, long-duration drift and temperature variation.

## Module structure

- `SignalStatistics.h`: intended public declarations and configuration interface.
- `SignalStatistics.cpp`: intended implementation.

## Validation and limitations

Low variance does not prove accuracy. Report test duration, sample rate, reference uncertainty and filter settling time.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
