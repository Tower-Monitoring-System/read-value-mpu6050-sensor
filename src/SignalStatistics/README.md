# SignalStatistics

`add(value, seconds, reference)` accepts finite samples. Welford's algorithm estimates mean, sample SD, and RMS. Min/max and peak-to-peak are tracked online. Regression against time estimates a trend in °/hour. Interpret it as drift only while the pose is fixed. MAE and RMSE include only pairs with a finite reference.

`JitterHistogram` returns the upper edge of the 100 µs bin for the requested absolute jitter percentile. For the overflow bin covering 20 ms and above, it returns the observed maximum. Percentiles are approximate at the bin resolution.
