# MPU6050 Inclination Monitor

## Calibration and baseline

- Keep the IMU still at boot or when you select **Calibrate**. The 120-second timeout starts with the first valid frame. Collecting 2,000 stationary samples takes about 40 seconds at 50 Hz. The monitor tolerates short gaps up to 80 ms and up to five missing frames in each 50-sample window. Motion or excessive noise restarts the stability check. The dashboard and API report bus errors, missing frames, gravity magnitude, noise, and out-of-range bias separately. Select **Calibrate** again to retry after a timeout.
- Calibrate the gyro in any supported stationary orientation. Saved NVS gyro bias remains unconfirmed until the current session collects fresh stationary data. The monitor loads verified accelerometer coefficients immediately and stores the measured die temperature with the gyro bias. The paper uses 25 °C as its reference temperature.
- Use **ACC bx by bz sx sy sz** to store verified accelerometer coefficients. In a six-face fixture, compute **offset = (plus + minus)/2** and **scale = 2/(plus - minus)** from each sensor axis's ±1 g means. Use **ACC LEVEL** only if an independent instrument confirms the fixture is level and structural +Z points up. It estimates offset from the reference vector, preserves the scale, and clears the affected baselines when complete.
- **Set baseline** collects **250 common stationary frames** for stages with valid gravity directions, including upright, tilted, and inverted poses. Continuous data takes about five seconds. The dashboard reports progress for up to 15 seconds. Motion discards the accumulated samples and capture waits for the original pose. Each stage stores its own normalized mean direction. Cancellation or timeout retains the previous baseline.
- If the gyro is unconfirmed, finish or cancel the current calibration, then confirm an **accelerometer-only** baseline. When a fusion stage is selected, this uses Calibrated as the source and stores only ready accelerometer stages. Switching stages uses the selected stage's own reference.
- Accuracy Test locks baseline changes. Changing DLPF clears all baselines. Filter tuning invalidates the affected stages' baselines. New gyro calibration invalidates fusion baselines and new accelerometer coefficients invalidate the stages that used the previous coefficients.

## Seven measurement modes

| ID | Stage | Processing |
|---:|---|---|
| 0 | Raw Accelerometer | Uncalibrated acceleration mapped to structural axes |
| 1 | Calibrated | Acceleration corrected for offset and scale |
| 2 | Complementary | Corrected and mapped gyro prediction with acceleration correction above 0.50 °/s, calibrated gravity at lower rates |
| 3 | Kalman Standalone | Kalman filter on calibrated acceleration direction |
| 4 | Complementary + Kalman | Independent Kalman filter on the Complementary stage's gravity observation |
| 5 | Moving Average | Vector moving average on the Calibrated stage |
| 6 | Hybrid Final | Normalized vector moving average on Complementary + Kalman |

Hybrid Final is the default. The Node-derived path uses **DLPF → calibration → axis mapping → Complementary → Kalman → Moving Average**. Defaults are **50 Hz**, **DLPF CFG 4**, **α = 0.98**, and **N = 10**. The MPU6050 produces data at 100 Hz, and the driver reads the latest frame on the 50 Hz schedule. The two Kalman stages keep independent Q/R settings and state. Defaults of **0.001 °² per 20 ms** and **0.03 °²** convert to about **3.046 × 10⁻⁷** and **9.139 × 10⁻⁶** on the unit sphere's tangent plane. Q scales with the elapsed time between accepted observations.

Near rest the Complementary stage uses calibrated gravity directly so residual gyro bias cannot accumulate ahead of Kalman. After a short gap of up to five sample slots and 100 ms, Hybrid Final can retain its window only when a fresh gravity observation is within 1° of the last published direction. Missing time is never integrated. The gap frame remains excluded from baseline, Accuracy Test, and alert decisions. Longer gaps or a changed pose rebuild the window.

Each stage uses its gravity direction for absolute and relative angles and Accuracy Test. Roll covers **±180°**, principal pitch **±90°**, and Spatial Tilt Z **0–180°**. Absolute Z is the angle to structural +Z. Relative Z is the separation between the current direction and the baseline of the same stage. Relative roll uses the shortest angular difference and relative pitch uses a signed difference. At the pitch poles, roll and relative roll are undefined while pitch, Z, and Z alerts remain available. Absolute yaw requires an independent heading reference.

Set **kMountingX/Y/Z** in [Config.h](src/Config.h) to the signed sensor axes that match the physical installation. The sketch defaults to identity mapping. Node enclosure mapping is installation-specific. For example, `{-3, 2, 1}` maps sensor −Z to structural X and sensor +X to structural Z. Both acceleration and gyro use this right-handed mapping after calibration in sensor coordinates.

See [the test report](TEST_REPORT.md) for archived comparisons of the vector filter, Euler filter, and earlier experimental stages.

## Accuracy Test

Enter an independent **TOPCON GM-55** reference in the same structural coordinate system. Accuracy Test defaults to **Relative** with a baseline and **Absolute** otherwise. It freezes the mode and baseline at the start. In Relative, enter signed Δroll and Δpitch and use the angle between the independent directions for Z. Blank Relative Z is **N/A** unless the API receives enough independent geometry to derive it. In Absolute, valid reference roll and pitch can establish Z, as can pitch at either pole. A supplied Z must agree within 0.10° when the independent geometry is sufficient. Leave all three blank for stability statistics.

The test waits five seconds and collects 30 or 60 seconds at 50 Hz using common valid timestamps. Roll uses shortest-arc error and contributes only when defined. Relative mode evaluates only stages with a baseline. **Download JSON** exports the mode, reference, baseline angles and vectors, per-axis sample counts, MAE, RMSE, maximum absolute error, bias, standard deviation, and peak-to-peak values.

## Serial and testing

| Command | Action |
|---|---|
| H, DEV, REL | Show help, detailed logs, or operational logs |
| 0 or T 0.1 0, X | Run a 60-second test in the default mode or stop the test |
| T ABS 0.1 0 or T REL 0.1 0 0.1 | Select Absolute or Relative. The final number is optional reference Z |
| G, C | Start or cancel gyro calibration |
| B, B ACC, B CANCEL, U | Capture a baseline, confirm accelerometer-only capture, cancel capture, or clear the baseline |
| ACC LEVEL or ACC bx by bz sx sy sz | Capture an offset using an independent level fixture or enter verified coefficients |
| I, R | Retry the connection or reset statistics |
| D 0 or D 1, M 0…6 | Disable or enable DLPF, or select a stage |
| F 0.98 0.001 0.03 10 0.30 | Set α, both Kalman Q/R values in degree-squared units, N, and the in-memory alert threshold |

Run `python tests/run_tests.py` with GCC or Clang C++17 and `node tests/test_dashboard.js`. Run `python tests/run_tests.py --benchmark` to compare static noise, the 0.5° step response, pose coverage, and host processing time. For the same harness against an older release, pass its `src` directory after `--benchmark`.

Run `python benchmarks/topcon/run.py` for the synthetic 13-pose × 5-repeat comparison of all seven stages, CSV and JSON results, plots, or synchronized real-data replay. See the [TOPCON GM-55 benchmark protocol](benchmarks/topcon/README.md).
