# MPU6050 Technical Test Report

## Node filter integration

The standalone monitor adopts the stationary gyro bypass, pose-checked short-gap recovery, and vector moving-average ring from `node-src` at `fe4519b`. It retains separate Kalman comparison stages, configurable window length, independent baselines, and the sketch's principal-pitch convention. Gyro calibration is still required for the three fusion stages. Diagnostic gyro prediction during rejected acceleration cannot feed the next Kalman observation.

### Before and after on the same synthetic acquisitions

The baseline build was `d6eccaa`. Both runs used seed 302055 and the same 50 Hz synthetic acquisition and reference model. The table lists Hybrid Final angle errors in degrees. Maximum is the largest absolute error across X/Y/Z. Static statistics cover 65 pose pairs per axis. The dynamic and vibration rows score samples.

| Dataset | Z MAE before → after | Z RMSE before → after | Maximum before → after |
|---|---:|---:|---:|
| Noisy static, absolute | 0.02797 → 0.02369 | 0.03260 → 0.02772 | 0.05781 → 0.05036 |
| Noisy static, relative | 0.01420 → 0.00474 | 0.01668 → 0.00560 | 0.03402 → 0.01354 |
| Dynamic, relative | 0.03296 → 0.04076 | 0.07057 → 0.12288 | 0.40573 → 1.18528 |
| Vibration, relative | 0.01191 → 0.02165 | 0.01338 → 0.02641 | 0.02628 → 0.08842 |

Relative static X/Y MAE changed from **0.01320° / 0.01324°** to **0.00430° / 0.00482°**. X/Y RMSE went from **0.01524° / 0.01556°** to **0.00520° / 0.00614°**. The new Hybrid Final passed all three thresholds on all axes for the relative static pairs. It remained above the absolute static thresholds. In the 0.5° ramp with linear acceleration, roll t90 improved from **1.021 s** to **0.561 s** and overshoot increased from **0.02461°** to **0.06698°**. Neither build established settling in that scenario. The test captures the trade-off between residual gyro drift near rest and rejecting acceleration disturbances under motion. Hardware accuracy requires synchronized independent measurements.

ESP32 Dev Module built with Arduino ESP32 Core 3.3.11 and `--warnings all`, using **1,043,364 bytes of flash (79%)** and **82,104 bytes of static RAM (25%)**. All 15 DSP/baseline/accuracy groups, driver/runtime integration, dashboard checks, and six benchmark tests passed. The regression tests exercise low-rate bias rejection, gyro prediction during motion, rejected-acceleration isolation, recovery after a stationary gap, and window rebuild after motion or a long gap.

## Archived TOPCON GM-55 synthetic comparison before the Node filter update

**SIMULATED — NOT EXPERIMENTAL TOPCON GM-55 DATA**

The benchmark used seed **302055**, the firmware cadence of **50 Hz**, and an independent mathematical reference. Each run used separate six-face and gyro calibration data. Each stage captured 250 stationary baseline frames at **+0.40°/−0.25°**. Each pose had a five-second settling interval and a two-second scoring window. The ideal and noisy static scenarios each used 13 poses × 5 repetitions. Three additional poses produced 15 separate pairs. See the [benchmark protocol](benchmarks/topcon/README.md).

The table reports **Z MAE / RMSE / maximum absolute error**, in degrees, across **65 noisy static pairs**. PASS required all 65 pairs and all three thresholds on X, Y, and Z. The benchmark generates full per-axis results in `summary.md` and `metrics.json`.

| Stage | Absolute Z | Relative Z | Absolute result | Relative result |
|---|---:|---:|---|---|
| Raw accelerometer | 0.31074 / 0.35659 / 0.52199 | 0.00908 / 0.01167 / 0.03759 | FAIL | FAIL |
| Calibrated | 0.02720 / 0.03353 / 0.08085 | 0.00649 / 0.00757 / 0.01522 | FAIL | PASS |
| Complementary | 0.02807 / 0.03274 / 0.05439 | 0.01259 / 0.01499 / 0.03044 | FAIL | FAIL |
| Kalman Standalone | 0.02385 / 0.02792 / 0.04587 | 0.00474 / 0.00555 / 0.01349 | FAIL | PASS |
| Complementary + Kalman | 0.02802 / 0.03266 / 0.05389 | 0.01341 / 0.01585 / 0.03181 | FAIL | FAIL |
| Moving Average | 0.02394 / 0.02797 / 0.04596 | 0.00488 / 0.00569 / 0.01333 | FAIL | PASS |
| Hybrid Final | 0.02797 / 0.03260 / 0.05343 | 0.01420 / 0.01668 / 0.03402 | FAIL | FAIL |

- **Ideal case.** All seven stages met the thresholds in both reference modes. In the noisy case, pooled within-hold relative Z SD was **0.00420°** for Hybrid Final and **0.01635°** for Kalman Standalone. Under vibration, per-sample relative Z RMSE was **0.01338°** and **0.13194°**, respectively. Within-hold spread and between-pose error are separate metrics.
- **Dynamic 0.5° case.** With a linear acceleration impulse, Hybrid Final reached roll t90 at about **1.021 s**, with **0.02461°** overshoot. No stage achieved a continuous 0.5 s settling interval within ±2% during the five-second window. A 120-second temperature ramp produced a Hybrid Final relative Z trend near **−0.805°/hour** with illustrative thermal coefficients.
- **Full range.** Pitch and Z yielded 10/10 pairs on every stage. Roll yielded 8/10 because two poses were at the pitch poles. GCC 16.2.0 on Windows measured about **0.85 µs** on average per update of all seven stages. Host object sizes were **1,016 bytes** for the pipeline, **212 bytes** for the frame, and **1,752 bytes** for calibration.
- **Verification.** The full benchmark, six benchmark tests, 14 DSP/baseline/accuracy groups, and driver, runtime, and dashboard checks passed. The benchmark lives outside the production sketch. Validate the physical fixture, sensor, and TOPCON instrument with synchronized replay.

## Full-range orientation using gravity directions

**Cause.** The Euler version `ba94035` stopped filtering when `|roll| ≥ 90°` or `|pitch| ≥ 80°`. Baseline capture, relative angles, Accuracy Test, and alerts were all affected. It published Hybrid Final and captured all seven baselines at **9/72** simulated poses. A correct axis mapping accommodates upright, side-mounted, or inverted sensor installation. The resulting structural coordinate system still has to cover actual tilts outside the old Euler limits.

**Algorithm.** Apply accelerometer offset/scale and gyro bias in sensor coordinates before applying the same right-handed mapping to both sensors. Complementary predicts with the inverse incremental gyro quaternion and corrects toward acceleration. Standalone and Hybrid use independent isotropic tangent-plane Kalman estimates. Small-angle conversion gives Q = **3.046 × 10⁻⁷** per 20 ms and R = **9.139 × 10⁻⁶**. Q scales with actual elapsed time. Moving Average and Hybrid Final average vector components, normalize the result, and reject near-cancelling windows. Other settings were **50 Hz**, **α = 0.98**, **N = 10**, and **DLPF CFG 4**.

**Ranges and singularities.** Absolute roll is ±180°, pitch is ±90°, and absolute and relative Z are 0–180°. A unit-vector YZ projection at or below 0.0001 makes roll undefined. Pitch and Z remain available. Relative roll uses the shortest arc, relative pitch uses a signed difference, and relative Z uses `atan2(|g₀ × g|, g₀ · g)`. Absolute yaw requires an independent heading reference.

**Baseline and Accuracy Test.** Each stage accumulates unit vectors over 250 common stationary frames, normalizes the mean, and derives the baseline angles. Capture allows 15 seconds and retains the old baseline on failure. Accuracy Test waits five seconds, measures for 30 or 60 seconds, and freezes the mode and baseline at the start. Z defines the common frame count. Roll uses shortest-arc error on defined samples. JSON reports per-axis counts, MAE, RMSE, maximum error, bias, SD, and peak-to-peak.

**Files and tests.** DSP changes covered `src/TiltCalculator`, `src/ComplementaryFilter`, `src/KalmanFilter`, `src/InclinationPipeline`, and `src/Config.h`. Runtime and dashboard changes updated validity and reference ranges. The layout and CSS were retained. Fourteen DSP/baseline/accuracy groups and driver, runtime, and dashboard tests passed, covering all 24 right-handed mappings, a 72-pose grid, crossings of roll ±180° and pitch ±90°, pole and inverted baselines, pole Accuracy Test counts, missing samples, and I²C recovery.

### Reproducible Euler comparison

The Euler implementation is archived at [commit ba94035](https://github.com/Tower-Monitoring-System/read-value-mpu6050-sensor/tree/ba940356cecce60183314bb9525633ede1890caa). Export it with `git archive ba94035 src` and pass its source directory to `python tests/run_tests.py --benchmark <SOURCE>`. Run the same harness against the vector implementation. Both runs used the same 50 Hz stream, 2,500 post-warm-up samples, and synthetic reference Z of 0.67082°. Cells show **Euler → vector**, in degrees.

| Stage | MAE | RMSE | Maximum absolute error | SD | Peak-to-peak | Bias |
|---|---:|---:|---:|---:|---:|---:|
| Kalman Standalone | 0.02735 → 0.02735 | 0.04170 → 0.04170 | 0.26994 → 0.26993 | 0.04089 → 0.04089 | 0.35857 → 0.35856 | +0.00820 → +0.00820 |
| Complementary + Kalman | 0.01092 → 0.01092 | 0.01444 → 0.01444 | 0.04660 → 0.04660 | 0.01203 → 0.01203 | 0.06327 → 0.06327 | +0.00799 → +0.00798 |
| Moving Average | 0.02938 → 0.02894 | 0.04490 → 0.04351 | 0.21475 → 0.20781 | 0.04405 → 0.04273 | 0.31990 → 0.31297 | +0.00870 → +0.00823 |
| Hybrid Final | 0.01081 → 0.01081 | 0.01430 → 0.01430 | 0.04633 → 0.04633 | 0.01187 → 0.01187 | 0.06189 → 0.06189 | +0.00798 → +0.00798 |

- **Pose coverage.** Hybrid Final was ready and all seven baselines were captured at **72/72** poses, versus **9/72** for Euler. At pitch ±90°, both Z readings were available and roll was undefined.
- **0.50° step.** Absolute and relative Hybrid Final Z reached 90% in **0.34 s** and settled within ±2% in **0.52 s**, matching Euler. Kalman Standalone and Complementary + Kalman settled in **0.42 s**. Both versions recorded zero overshoot in this ideal test.
- **Host timing.** With GCC 16.2.0 `-O2` on Windows and a captured baseline, five runs of 300,000 frames yielded **1.169 µs** median for Euler (1.135–1.201) and **1.163 µs** for vector (0.696–1.287). The ranges overlap. Host timing excludes ESP32 I²C, Wi-Fi, and scheduling.
- **Build.** ESP32 Dev Module with ESP32 Arduino Core 3.3.11 and `--warnings all`, with matching SHA-256 hashes for 32 firmware files. The build used **1,042,596 bytes of flash (79%)** and **82,152 bytes of static RAM (25%)**. DSP state, windows, and vector sums use fixed storage.

### Remaining hardware validation

Use **SDA GPIO18, SCL GPIO19**, and the actual mounting map. Synchronize MPU6050 and **TOPCON GM-55** across **13 poses × 5 independent repetitions**. Log timestamps, configuration, valid counts, processing time, and 50 Hz jitter. The targets MAE < 0.010°, RMSE < 0.015°, and maximum absolute error < 0.030° require this hardware comparison.

## Roll/pitch Kalman results at `5871484`

Relative to `8194a7f`, Standalone Kalman filtered calibrated accelerometer roll and pitch and continued without a confirmed gyro. Complementary + Kalman used a separate Kalman pair on Complementary roll and pitch. Hybrid Final averaged those outputs and reconstructed Z from the final angles. The previous implementation filtered absolute Z, so X/Y and relative Z bypassed Kalman.

- **InclinationPipeline** managed four scalar Kalman states and two Hybrid Final windows. **KalmanFilter** validated parameters, seeded on the first valid sample, and scaled covariance increase by actual Δt. **TiltCalculator** reconstructed gravity and calculated absolute Z as `atan2(hypot(gx, gy), gz)`.
- Baseline retained 250 common stationary frames and separate stage directions. Display, relative Accuracy Test, and alerts used `wrap180(roll − roll₀)`, `pitch − pitch₀`, and `atan2(|g₀ × g|, g₀ · g)` against the corresponding stage reference. Configuration changes invalidated only dependent stages. DLPF and calibration retained their existing control and reset paths.
- **Config.h** retained **50 Hz**, a **20 ms** period, **α = 0.98**, **Q = 0.001 °² per 20 ms**, and **R = 0.03 °²**. The ten-sample moving average and DLPF CFG 4 were kept. All four Q/R pairs could be set independently and the Serial `F` command still set common values. Complementary integrated gyro rate while Kalman predicted only covariance. Their combined output was temporally correlated.
- **tests/test_dsp.cpp** checked each axis, stage independence, a 24 ms timestamp interval from zero, signed changes, a nonzero Accuracy Test baseline, missing samples, reconfiguration, and recovery. Twelve DSP/baseline/accuracy groups and driver, runtime, and dashboard checks passed. A 180,000-frame stationary test exercised long-term behavior with corrected gyro bias.
- The public ESP32 Dev Module build used Arduino CLI, ESP32 Arduino Core **3.3.11**, and `--warnings all`. SHA-256 hashes matched 32 firmware files. Flash use was **1,042,256 bytes (79%)**, up **836 bytes**, and static RAM was **82,152 bytes (25%)**, up **200 bytes**. DSP objects and rings used fixed-size storage.

### Comparison on the same synthetic stream

Run `python tests/run_tests.py --benchmark`, or pass the source directory from `8194a7f` after `--benchmark`. Both builds received the same data. The static pose was roll/pitch 0.60°/−0.30°, with corrected gyro bias of 12/−17/6 °/s, two correlated accelerometer axes, and a 1.4° spike every 173 samples. After 500 warm-up samples, 2,500 samples were scored against absolute reference Z of 0.67082°. Errors are in degrees.

| Stage and version | MAE | RMSE | Maximum absolute error | SD | Peak-to-peak | Bias |
|---|---:|---:|---:|---:|---:|---:|
| Raw / Calibrated, both versions | 0.08243 | 0.13818 | 1.49381 | 0.13794 | 1.64359 | +0.00868 |
| Complementary, both versions | 0.01135 | 0.01507 | 0.05069 | 0.01278 | 0.07031 | +0.00800 |
| Kalman Standalone, `8194a7f` | 0.02777 | 0.04297 | 0.27968 | 0.04209 | 0.36828 | +0.00870 |
| Kalman Standalone, updated version | 0.02735 | 0.04170 | 0.26994 | 0.04089 | 0.35857 | +0.00820 |
| Complementary + Kalman, both versions | 0.01092 | 0.01444 | 0.04660 | 0.01203 | 0.06327 | +0.00799 |
| Moving Average, both versions | 0.02938 | 0.04490 | 0.21475 | 0.04405 | 0.31990 | +0.00870 |
| Hybrid Final, both versions | 0.01081 | 0.01430 | 0.04633 | 0.01187 | 0.06189 | +0.00798 |

The 0.50° roll step from a level baseline used an ideal one-period gyro impulse. Time zero was the first sample after the step. Cells show **absolute / relative Z**. Settling required remaining within ±2% to the end of the ten-second window. Both builds recorded 0.00000° overshoot.

| Stage | Previous t90 (s) | Updated t90 (s) | Previous settling (s) | Updated settling (s) |
|---|---:|---:|---:|---:|
| Kalman Standalone | 0.24 / 0.00 | 0.24 / 0.24 | 0.42 / 0.00 | 0.42 / 0.42 |
| Complementary + Kalman | 0.24 / 0.00 | 0.24 / 0.24 | 0.42 / 0.00 | 0.42 / 0.42 |
| Hybrid Final | 0.34 / 0.18 | 0.34 / 0.34 | 0.52 / 0.18 | 0.52 / 0.52 |

In this static case, Kalman Standalone reduced SD and maximum error. The Complementary stages yielded equivalent absolute Z metrics at the reported precision. Filtering X/Y consistently increased relative Z settling time. The ten-sample Hybrid Final window added about 0.10 s compared with Complementary + Kalman.

On Windows with GCC 16.2.0 `-O2`, median `InclinationPipeline::update()` time with a captured baseline rose from **0.253 µs/frame** (0.249–0.276) to **0.333 µs/frame** (0.329–0.341), across five runs of 300,000 frames per build. This included all seven stages and relative Hybrid Final Z. I²C, Wi-Fi, and FreeRTOS scheduling require on-board measurement.

### Remaining validation

The neighboring MATLAB CSV files are model output. The telemetry workbook contains processed X/Y/Z and battery readings. A firmware comparison requires synchronized timestamped raw MPU6050 samples and an independent reference.

With a **TOPCON GM-55**, collect **13 spatial poses × 5 independent repetitions = 65 pairs**. Log the filter settings, temperature, baseline state, common valid timestamps, and reference readings. Measure ESP32 processing time and 50 Hz jitter. The targets **MAE < 0.010°**, **RMSE < 0.015°**, and **maximum absolute error < 0.030°** require independent data.

## Multi-sample baseline and relative Accuracy Test at `8194a7f`

- The regression reproduced a baseline committed after one frame. Earlier ReferenceCapture read the absolute angle of each stage. The fix required 250 common stationary timestamps within 15 seconds. Each stage stored unwrapped mean roll, mean pitch, absolute Z, and a normalized mean gravity vector. Short missing samples were skipped. Motion discarded the active accumulation. Cancellation or timeout kept the saved baseline.
- Accuracy Test froze mode and baseline at start. With baseline roll **−1.500°**, absolute roll **−0.990°**, and relative reference **+0.500°**, measured relative roll was **+0.510°**. MAE, RMSE, maximum error, and bias were each **0.010°** on one sample. The same sample in Absolute with **+0.500°** reference gave **1.490°** MAE. Relative Z was **N/A** without a direct reference or sufficient independent geometry.
- Ten DSP/baseline/accuracy groups and driver, runtime, and dashboard tests passed. Coverage included the complete 250-sample capture, tilted poses, one missing frame, motion, timeout, cancellation, retry, per-stage invalidation after calibration, baseline locking during capture, Z geometry, and JSON export. Dashboard markup and CSS were retained.
- ESP32 Dev Module built with `--warnings all`. The build matched 32 firmware files and excluded local Wi-Fi configuration. It used **1,041,420 bytes of flash (79%)** and **81,952 bytes of static RAM (25%)**, up **6,096 bytes flash** and **3,176 bytes RAM** from `227d72d`. Fixed accumulators, per-stage baselines, Accuracy snapshots, and the JSON buffer used the additional RAM. On-board timing was pending.
- Confirm the **0.010° MAE**, **0.015° RMSE**, and **0.030° maximum absolute error** targets with a synchronized TOPCON GM-55 comparison. Synthetic tests verified the coordinate system and calculations.

## Results at `227d72d` and earlier comparisons

### Causes and regression coverage

| Symptom | Cause in the code | Fix and coverage |
|---|---|---|
| Waiting for gyro calibration, then Timeout | The prior task started counting immediately while the IMU could still be offline. An instantaneous gyro reading above 5 °/s was treated as motion even with static bias. | The regression left the IMU offline for over 120 seconds. The fixed timer starts on a valid frame and calibration finished at 35°/−20° with synthetic bias 12/−17/6 °/s. Tests covered missing frames, sensor noise, motion, timeout, and retry. |
| Blank fusion filters after timeout | Fusion required valid bias and Moving Average was the final fusion stage. | Four accelerometer stages ran independently. Three fusion stages required confirmed bias. NVS validation covered version, CRC, and coefficient ranges. Verified accelerometer calibration loaded immediately and old gyro bias remained unconfirmed until measured again. |
| Set Baseline unavailable | The previous code checked only the final stage. | Capture used the selected stage after 15 stable samples and exposed a confirmation for accelerometer-only capture. Tests covered nonzero poses, changing stages, missing data, and recovery. |
| Accuracy covered only one stage | The earlier code accumulated only the selected stage. | The test used the intersection of valid timestamps across seven stages or the four acceleration stages with unconfirmed gyro at start. Tests covered metrics, missing reference axes, invalid frames, settling, and JSON download. |

The device specification lists initial zero-rate offset of ±20 °/s at 25 °C. Firmware rejected bias outside ±25 °/s per axis. Stationarity checks used gravity norm, gyro and gravity direction changes, and SD in both 50-sample windows and the whole session. A stationary fixture is required because constant yaw rotation can resemble gyro bias on a six-axis IMU. Bias temperature was the measured die temperature. See the [MPU-6000/MPU-6050 specification, section 6.1](https://www.ic-components.se/files/bb/MPU-6050.pdf#page=12).

### Methods and parameters at `227d72d`

The review compared equations (4)–(17) and the experimental methods of **CTUJoISD-inclination monitoring system_Revised-04-11-26.docx**. The paper used 2.000 offset samples on a verified level plane at 25 °C. Firmware requires an independently verified level fixture for **ACC LEVEL**. Scale comes from separately measured six-face coefficients via **ACC**. Baseline stores the measurement pose.

- Roll = atan2(Ay, Az), pitch = atan2(−Ax, hypot(Ay, Az)), and accelerometer Z = atan2(hypot(Ax, Ay), Az). Relative Z uses atan2 of the cross-product magnitude and dot product of the two gravity vectors.
- The reference pipeline used Euler roll/pitch derivatives from body rates p/q/r with actual elapsed time. The random-walk Kalman filtered geometric Z. Complementary used α = 0.98, Kalman used Q = 0.001 °² per 20 ms and R = 0.03 °², and two moving-average windows used N = 10.
- FS_SEL = 0 and AFS_SEL = 0 gave 131 LSB/(°/s) and 16.384 LSB/g. **DLPF_CFG = 4** selected nominal bandwidths of 20 Hz for gyro and 21 Hz for accelerometer. **SMPLRT_DIV = 9** with DLPF on and **79** with it off gave 100 Hz gyro ODR. ESP32 read fresh data at 50 Hz using data-ready. See the [MPU-6000/MPU-6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf).
- Experimental median and thermal stages were removed from the ESP32 build. The small-angle approximation and comparisons are in the [d58b6c4 report](https://github.com/Tower-Monitoring-System/read-value-mpu6050-sensor/blob/d58b6c47147597d508089eaf3fb8cee4858f26ae/TEST_REPORT.md). At roll/pitch 45°/45°, vector geometry gives 60°, and the example approximation from the two paper angles gives about 54.08°.

### Host verification at `227d72d`

- Arduino CLI compiled ESP32 Dev Module with ESP32 Arduino Core 3.3.11 and `--warnings all`. The 32 firmware files matched the workspace by SHA-256, excluding local Wi-Fi configuration. Flash use was **1,035,324 bytes (78%)** and static RAM use was **78,776 bytes (24%)**. Per-stage statistics added RAM and removing experimental stages reduced work per sample. On-board timing was pending.
- `python tests/run_tests.py` used GCC C++17 and strict warnings. Eight DSP/accuracy groups and driver/runtime integration passed, covering valid and not-ready data, AD0, gyro clipping, DLPF changes, disconnect, and recovery. Runtime simulated zero to three readers, filter edits, calibration, confirmed baseline, and two missed slots. Physical jitter and Wi-Fi costs were outside the simulation.
- Tests covered nine roll/pitch poses from −1° to +1° in 0.25° steps, axis mapping, and one hour of synthetic stationary sampling (180,000 frames). The ideal case with correctly removed bias showed no integration drift.
- `node tests/test_dashboard.js` checked the seven choices, default Hybrid Final, switching stage history, disconnection, zeros, missing values, baseline confirmation, command receipts, and JSON download. The dashboard layout and CSS were retained.
- Headless Chrome verified matching CSS, seven modes, and no horizontal overflow at 360, 430, or 1280 px. A synthetic replay with 150 frames and one invalid frame produced 131 eligible comparison frames across the seven stages.
- Over 2,500 noisy post-warm-up frames with spikes, Hybrid Final reduced Z SD from 0.13794° in Raw to 0.01187°. Independent Moving Average gave 0.04405°. Ideal 0.10°, 0.20°, 0.30°, and 5.00° steps settled to ±2% in 0.52 s with Hybrid Final and ideal gyro.

| Stage | Z SD (°) | Z peak-to-peak (°) |
|---|---:|---:|
| Raw / Calibrated with identity coefficients | 0.13794 | 1.64359 |
| Complementary | 0.01278 | 0.07031 |
| Kalman Standalone | 0.04209 | 0.36828 |
| Complementary + Kalman | 0.01203 | 0.06327 |
| Moving Average | 0.04405 | 0.31990 |
| Hybrid Final | 0.01187 | 0.06189 |

### Hardware comparison at `227d72d`

COM6 provided logs from the installed firmware. This round built and ran host tests. Targets of approximately 0.010° MAE, 0.015° RMSE, and 0.030° maximum error remained open. Collect independent reference data at 50 Hz over nine poses within ±1°, at known temperatures, after settling, and under zero to three Wi-Fi clients. Log common counts, error metrics, bias, SD, drift, response, jitter, deadlines, heap, and stack. Tune DLPF, α, Q/R, and N on a training set, then score the held-out data.

Use `python tests/run_tests.py --replay capture.csv` with `time_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c,status,ref_tilt_deg`. Status 1 means valid and 0 means invalid. Put only independent reference angles in `ref_tilt_deg`. Use `nan` when a reference is unavailable.
