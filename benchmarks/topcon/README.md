# TOPCON GM-55 synthetic reference benchmark

**SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA**

The host compiles the production C++ pipeline, filters and calibration. An independent Python fixture generates reference orientations and sensor acquisitions. All seven stages receive the same sample and timestamp in one production call. The Arduino sketch excludes the benchmark.

## Run

Use Python 3.10+, GCC or Clang with C++17 support, and Matplotlib for PNG plots. Use `--no-plots` for a standard-library-only run and `--cxx` or `CXX` to select a compiler outside PATH.

```sh
python benchmarks/topcon/run.py --out benchmarks/topcon/output
python benchmarks/topcon/run.py --scenario static --reference instrument --reference-sd-deg 0.002 --posture 0.75 -0.40 --out benchmark-instrument
python benchmarks/topcon/test_topcon.py -v
```

Repeat `--scenario` to select cases. `--seed` sets the master seed. The default independent reference is mathematical ground truth, including for noisy sensor scenarios. Instrument mode draws a Gaussian error on each axis using the specified 1σ in degrees. It holds one draw per static reference and baseline, and one offset over the dynamic event. This setting describes a hypothetical measurement setup.

## Protocol

1. Each session starts with 250 independent stationary samples in each of six signed sensor orientations. Face means yield diagonal accelerometer offset and scale via the production `SensorCalibration::setAccelerometer()` entry point. The production gyro calibration uses its own stationary sensor samples. Fixture, sensor, timing and reference draws use separate seed streams.
2. At **roll +0.40°, pitch −0.25°**, the production pipeline collects **250** eligible stationary frames and stores its own normalized baseline for each stage. The independent reference origin comes from the fixture. Each repetition preserves both origins as it moves between postures.
3. `ideal` and `static` each evaluate **13 standard postures × 5 independent repetitions**, at the production cadence of **50 Hz**. The distinct custom dataset starts with (1.472°, 0°), (0°, 0.715°), and (1.472°, 0.715°). `--posture ROLL PITCH` appends to that dataset. Body-frame gyro and gravity follow a raised-cosine roll/pitch trajectory at fixed yaw using actual timestamps.
4. Static scoring excludes the transitions and the next **5 s**. The following **2 s** are the only scored slots. Each representative estimate uses the mean of valid samples, with circular averaging for roll and at least **80%** eligible slots per axis. Invalid slots are counted. Reference roll at a pole is reported as undefined. The filters use their production settings throughout calibration and scoring. Reserve different seeds and profiles for any subsequent tuning and held-out validation.

| Scenario | Scored data |
|---|---|
| `ideal` | Standard and custom sets with an ideal sensor. |
| `static` | Standard and custom sets with configured noise, bias, jitter and missing slots. |
| `dynamic` | A 0.5° ramp over 0.20 s with an additive specific-force pulse, followed for a total of five seconds. t10 and t90 are relative to ramp onset. Final settling requires a 0.50 s or longer uninterrupted interval within ±2%. Absolute scoring includes production-marked prediction where available. |
| `temperature` | Fixed pose and die-temperature ramp over 120 s by default. Drift is the fitted error slope in degrees/hour over that interval. |
| `vibration` | Fixed pose, 12 s of sinusoidal specific force, nominally 0.025 g at 12 Hz. |
| `full_range` | Ten ideal poses including inversion, the ±180° roll seam and both pitch poles. |

### Sensor profile

Pass `--profile file.json` to override these defaults. `metrics.json` records all resolved settings. Three-element arrays use sensor X/Y/Z except `external_linear_g`, which is a specific force in the structural frame. The simulator uses the inverse of the configured mounting permutation when synthesizing sensor acquisitions.

| JSON keys | Meaning |
|---|---|
| `accel_noise_g`, `gyro_noise_dps` | Gaussian per-axis standard deviation |
| `accel_offset_g`, `accel_gain`, `accel_cross_axis` | Offset, scale and coupling from the next axis (X ← Y ← Z ← X) |
| `gyro_bias_dps`, `gyro_drift_dps_per_s` | Initial offset and linear time drift |
| `accel_temp_g_per_c`, `gyro_temp_dps_per_c` | Linear coefficients relative to 25°C |
| `accel_lsb_per_g`, `gyro_lsb_per_dps` | Quantization and signed 16-bit clipping. Zero bypasses them. |
| `vibration_g`, `vibration_hz`, `external_linear_g` | Vibration and dynamic specific-force perturbations |
| `jitter_us`, `missing_probability` | Uniform timestamp jitter bound and probability of a lost slot |
| `temperature_rise_c`, `temperature_seconds` | Size and duration of the temperature ramp |

### Outputs and interpretation

- `summary.md` compares the three axis MAEs and RMSEs and the worst maximum error among axes. Standard PASS requires **65 valid pairs per axis** and strict MAE < 0.010°, RMSE < 0.015° and Max Error < 0.030° on every axis.
- `metrics.json` captures configuration, fit and baseline metadata, per-axis counts and metrics, response, drift and host timing. SD and peak-to-peak describe signed errors. Pooled within-hold SD describes noise around each hold's own mean. Timing covers a whole production update and object sizes use the host ABI.
- `pairs.csv` contains one row per pose, repetition and filter. `samples.csv` contains one row per scored slot and filter. Both include absolute and relative angles and errors. Roll uses the shortest signed error. Relative Z uses gravity-vector separation. Blank cells denote unavailable values.
- PNG plots cover MAE, RMSE, reference versus estimate and error versus time. The simulation starts at the acquisition boundary. Hardware DLPF dynamics, thermal hysteresis, real fixture geometry and ESP32 timing require separate experiments.

## Replay synchronized paired CSV

`--save-input` produces example replay files. For actual paired data, use one session with the following header. Absolute Z is derived from the independent structural roll/pitch measurements, including when roll is blank at pitch ±90°. Replay reports the source as unverified unless the input carries the synthetic provenance marker.

```csv
phase,dataset,posture,sequence,time_us,status,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temperature_c,ref_roll_deg,ref_pitch_deg
```

- Provide `cal+x`, `cal-x`, `cal+y`, `cal-y`, `cal+z`, `cal-z`, `gyro` and `baseline` phases in that order with enough frames for production calibration and baseline. Supply the fixed independent origin on at least one baseline row.
- Subsequent `transition` and `settle` rows advance the filters outside scoring. `measure` is scored as a static hold, with distinct posture IDs per hold. `event` or `stress` score continuous data. Supply independent reference angles on scored rows.
- Use sensor-frame acceleration, gyro and temperature. Keep `sequence` and `time_us` strictly increasing. Include missing scheduled slots as `missing` rows to preserve the denominator. Other statuses are `valid`, `offline`, `starting`, `i2c_error`, `accel_saturated` and `gyro_saturated`.
- Replay reports observed counts and statistics for one session. PASS/FAIL is reserved for complete 65-pair simulated datasets.

```sh
python benchmarks/topcon/run.py --replay synchronized_session.csv --out benchmark-replay
```
