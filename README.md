# experiments-cpp

C++20 practice, aimed at embedded and robotics-style code: small,
dependency-free programs where the point is the design (ownership,
interfaces, no allocation on the data path) rather than the feature list.

| Path | What it is |
| --- | --- |
| [`auv-simulator/`](auv-simulator/) | Simulator of the depth-keeping of an autonomous underwater vehicle: simulated sensors, filters, a mission state machine with a PID depth controller, a telemetry bus with observers. Unit-tested with Catch2 (vendored). |
| [`exercises/`](exercises/) | Stand-alone single-file exercises: bit manipulation on a status register, polymorphism and virtual destructors, RAII and `unique_ptr`, producer/consumer with `mutex` and `condition_variable`. |

## Build

Needs `g++` with C++20 support and `make`. Nothing else to install.

```
cd auv-simulator
make test       # unit tests
make run        # the simulator
make sanitize   # the unit tests under AddressSanitizer and UBSan
```

Each exercise carries its own build line in its header comment.

CI (`.github/workflows/ci.yml`) runs `make test` and `make sanitize` for
the simulator, and compiles every exercise with `-Wall -Wextra`.
