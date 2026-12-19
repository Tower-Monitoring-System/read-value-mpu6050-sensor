# MonitorRuntime

The sensor task uses `vTaskDelayUntil` for its 20 ms schedule and `esp_timer_get_time` for monotonic timestamps. Snapshots and commands use static queues. I²C transactions have a 4 ms timeout. Web, Serial, and NVS writes run outside the sensor task. Counters distinguish startup, no new sensor data, transaction failures, and missed slots. Measure deadline and jitter on the ESP32.

`ReferenceCapture` freezes Absolute or Relative mode, the baseline, and DLPF at start. Relative requires a baseline for each participating stage. Z uses common valid gravity timestamps, including at Euler singularities. Roll uses shortest-arc error and excludes undefined values. The JSON reports axis-specific counts and uses the Z count for common samples. Stage selection preserves the acquisition settings. Baseline, calibration, and configuration writes are rejected during an active capture.
