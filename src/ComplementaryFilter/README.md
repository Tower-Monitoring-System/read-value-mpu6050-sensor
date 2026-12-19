# ComplementaryFilter

`update(accelerationDirection, gyroDps, dtSeconds)` initializes the unit gravity direction from valid acceleration. It predicts with an inverse incremental quaternion from the measured body rate and elapsed time, then corrects toward acceleration with weight `1 - α`. A zero acceleration vector requests prediction only after initialization.

The pipeline supplies bias-corrected, mapped gyro readings. When rate is at or below 0.50 °/s, it resets gyro prediction and uses calibrated gravity directly to keep residual gyro bias out of Kalman. It skips the unobserved integral across missing samples. A diagnostic prediction during dynamic acceleration is excluded from Hybrid Final, baseline, and Accuracy Test.
