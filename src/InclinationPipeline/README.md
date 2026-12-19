# InclinationPipeline

`update(sample, calibration, selected)` returns all seven stages for the same frame. Each stage stores its gravity direction and derived angles. `selected` selects the relative output. The four accelerometer-only stages remain usable without a confirmed gyro. Hybrid Final averages and normalizes the gravity vectors from Complementary + Kalman.

Calibration is applied in sensor coordinates before the right-handed axis mapping. The Complementary observation uses calibrated gravity at low angular rates. Motion above 0.50 °/s uses bias-corrected gyro and actual elapsed time. The pipeline discards the gyro integral across a gap. It retains the Hybrid Final window for gaps of at most five slots and 100 ms only if the new direction confirms the previous pose within 1°. The gap still breaks chart continuity and cannot contribute to alerts, baseline, or Accuracy Test. Longer gaps rebuild the window, and a filter configuration change invalidates affected baselines.

`startBaseline(frame, nowUs, stage, accelFallback)` starts capture with a 15-second limit. `setBaseline(frame, stage, accelFallback)` uses the latest frame's time. Each participating stage collects 250 common stationary frames, normalizes the mean direction, and derives the reference angles from it. Cancellation or timeout retains the previous reference.

`Baseline::relative()` uses the selected stage's baseline and computes Z with the cross and dot products of the two gravity directions. Display, Accuracy Test, and Hybrid Final alerts share this calculation.
