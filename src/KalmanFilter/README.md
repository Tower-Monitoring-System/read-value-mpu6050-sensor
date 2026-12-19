# KalmanFilter

`update(measurement, elapsedPeriods)` receives a unit gravity direction. It assumes isotropic tangent-plane noise and uses one scalar covariance P for both tangent dimensions. The first observation initializes the direction and sets P to R. Subsequent updates compute P′ = P + Q × Δt/20 ms and K = P′/(P′ + R), then advance a fraction K along the shortest arc toward the measurement. Updating P as K × R preserves precision when K is near one.

At small angles, a unit vector's tangent displacement approximates the angle in radians. Initial Q/R values are converted from degrees squared by multiplying by (π/180)². Q is defined per 20 ms and scales with elapsed time between accepted observations. Standalone receives calibrated acceleration. Hybrid receives the Complementary observation, which uses calibrated gravity near rest. Complementary output can be correlated in time, so validate accuracy against an independent reference.
