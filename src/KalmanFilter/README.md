# Kalman Filter

## Overview

Smooths the spatial inclination estimate after complementary filtering.

## Operating principle

Use a scalar random-walk model: x_pred = x; P_pred = P + Q; K = P_pred / (P_pred + R); x = x_pred + K × (z − x_pred); P = (1 − K) × P_pred. Here z is the measured spatial tilt.

## Configuration

Q = 0.001; R = 0.03 (paper). Initialize x from the first valid measurement and select a positive initial covariance.

## Module structure

- `KalmanFilter.h`: intended public declarations and configuration interface.
- `KalmanFilter.cpp`: intended implementation.

## Validation and limitations

Q and R are covariance parameters; tune them against reference data. This scalar filter does not explicitly estimate gyroscope bias.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
