# MovingAverageFilter

`update(Vec3)` uses the Node's fixed-capacity vector ring buffer with a shared index and three double-precision running sums. Each update costs O(1). The sketch retains configurable window lengths from 1 through the capacity in Config, with a default of ten. The filter returns an empty direction until the window is full and invalid input does not advance the ring.

Moving Average and Hybrid Final use independent windows. The pipeline normalizes the mean only when it has a clear direction. Averaging vectors preserves the correct direction when roll crosses ±180°.
