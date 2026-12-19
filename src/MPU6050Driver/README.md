# MPU6050Driver

Supply a `TwoWire&` and `BusConfig`, then call `begin()` once to prepare Wire and its buffers. Call `read(timeUs, sequence)` with a monotonic timestamp. Address detection, reset, wake, configuration readback, and data-ready checks are spread over multiple calls.

`Sample` contains seven raw counts, acceleration in g, angular rate in °/s, die temperature in °C, and status. The 15-byte burst contains INT_STATUS and 14 data bytes. Check the status before using observations. The 100 Hz hardware ODR lets the 50 Hz host schedule read the latest frame without matching clock phases. Repeated failures trigger bounded reconnect attempts. `begin()` initializes both supported I²C address handles before the task starts. Select the bus speed at build time because Arduino Core reallocates handles when changing speed.
