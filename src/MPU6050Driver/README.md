# MPU6050 Driver

## Overview

Acquires three-axis acceleration, angular velocity and sensor temperature over I2C.

## Operating principle

Configure the sensor registers, read signed raw measurements, convert them to physical units, and report communication failures. The internal DLPF is configured here rather than implemented as a separate software filter.

## Configuration

SDA: GPIO 21; SCL: GPIO 22; accelerometer: ±2 g; gyroscope: ±250 °/s; initial sampling rate: 50 Hz; optional DLPF: 5 Hz.

## Module structure

- `MPU6050Driver.h`: intended public declarations and configuration interface.
- `MPU6050Driver.cpp`: intended implementation.

## Validation and limitations

Verify the device address, sample timing, scale factors and I2C errors. Never substitute zero for a failed measurement.

## Project integration

This module belongs to `read-value-mpu6050-sensor`, an ESP32-based structural inclination monitoring project. This README describes the intended design; verify the actual API and implementation against the source files.
