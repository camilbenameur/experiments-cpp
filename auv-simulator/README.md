# AUV mission simulator

Simulator of the depth-keeping of an autonomous underwater vehicle. It
dives to a target depth, holds it, then returns to the surface, while
every measurement travels on a telemetry bus. Each module has unit tests
(Catch2, vendored as a single header: nothing to install).

```
make test       # builds and runs the unit tests
make run        # one mission: descend to 10 m, hold 20 s, ascend
make sanitize   # the unit tests under AddressSanitizer + UBSan
```

Options for the simulator (`make run ARGS="--seed 7 --csv out.csv"`):

- `--seed N`: seed of the current disturbance (default 1). Same seed, same
  output, byte for byte
- `--csv FILE`: also write every sample to a CSV file
- `--fault-at TICK`: the depth sensor returns NaN from that tick, to see
  the abort path

Exit code: 0 if the mission ended on the surface, 2 if it was aborted,
1 for a usage error.

## Modules

| Module | Role |
| --- | --- |
| `ring_buffer.hpp` | Statically allocated ring buffer (no heap on the data path) |
| `sensor.hpp`, `sensors.*`, `sensor_factory.*` | `Sensor` interface, depth and temperature sensors, factory returning `unique_ptr<Sensor>`. The depth sensor injects a 999 m spike every 17 ticks |
| `filter.*` | Sliding-window filters (Template Method): moving average and median |
| `sample.hpp` | A timestamped measurement, raw and filtered value side by side |
| `mission.*` | `Mission` state machine, `DepthController`, `SensorWatchdog` |
| `telemetry.*` | `TelemetryBus`, `Observer` interface, RAII `Subscription` |
| `observers.*` | `ConsoleObserver` (log) and `CsvObserver` (file) |
| `vehicle.*` | Vertical dynamics of the vehicle, with a seeded disturbance |
| `simulation.*` | One mission run: sensors, filters, watchdog, mission, vehicle, bus |
| `main.cpp` | Command line, observers, exit code |

The mission loop lives in `simulation.*` rather than in `main.cpp` so
that the tests can run whole seeded missions.

### Data path

```
vehicle depth -> DepthSensor -> MedianFilter(5) -> Mission -> command -> vehicle
                       |                              ^
                       +-> SensorWatchdog -- fault ---+
every tick: depth, temperature, thrust Samples -> TelemetryBus -> observers
```

### Mission state machine

```
Idle -> Descend -> Hold -> Ascend -> Surface
          |          |        |
          +----------+--------+---> Abort
```

- Idle to Descend: `start()`
- Descend to Hold: the filtered depth stayed within `tolerance` (0.25 m)
  of the target for `settleTicks` consecutive ticks
- Hold to Ascend: after `holdTicks` ticks
- Ascend to Surface: filtered depth at or shallower than `surfaceDepth` (0.3 m)
- Any running phase to Abort: the sensor watchdog tripped, or the
  filtered depth exceeds `maxDepth`
- Surface and Abort are terminal: a mission that aborted never resumes,
  even if the sensor recovers. In Abort the command is full ascent, open
  loop, since the depth measurement is no longer trusted

The whole transition table is `isAllowedTransition()`, and `Mission`
throws `std::logic_error` on an illegal one. The sensor watchdog trips
after 3 consecutive implausible raw readings (NaN, or outside
-1 to 500 m); the periodic spike of the depth sensor is isolated, so it is
absorbed by the median filter and never trips it.

### Controller

`DepthController` is a PID on the filtered depth. Its output is a thrust
fraction in [-1, 1] (positive pushes down).

- **PID rather than PI**: the vehicle behaves like an integrator with
  drag (command gives acceleration, depth is its double integral). With PI
  only, the loop overshoots the target noticeably; the derivative term
  adds the damping. It acts on the measurement, not on the error, so a
  setpoint change does not kick the output
- **Integral term**: the vehicle is slightly buoyant, so holding a depth
  needs a constant downward thrust that only an integral can supply
- **Output saturation**: the command is clamped to the thrust range
- **Anti-windup, by conditional integration**: while the output is
  saturated and the error pushes it further into saturation, the integral
  stops growing (and it is clamped to the output range). During the
  initial descent at full thrust it would otherwise load a large integral
  that would then be paid back as overshoot. It is simpler than
  back-calculation and needs no extra tuning gain
- During Ascend the setpoint slides up from the target at 0.5 m/s down to
  0.5 m above the surface, so the approach is not asymptotic and the
  vehicle is not asked to jump from 10 m to 0 m

The default gains (`kp` 0.9, `ki` 0.05, `kd` 1.6) were chosen by trying a
few values on the default scenario with seeds 1 to 3, looking at the
worst depth error while holding. They are not the result of a formal
design.

### Telemetry bus

`publish()` iterates over a copy of the subscriber list and checks, before
each call, that the observer is still subscribed. An observer can
therefore unsubscribe itself or another observer from inside a callback:
nobody is skipped or called after being removed. An observer added during
a publish receives from the next one. The bus does not own observers; use
`Subscription` to tie an unsubscribe to a scope. The bus is not
thread-safe.

### Vehicle model

`acceleration = 0.8 * command - 0.1 - 0.8 * velocity + 0.05 * noise`, with
`noise` uniform in [-1, 1] from a seeded `std::mt19937` and a fixed time
step of 0.1 s. The surface is a floor. It is a toy model, not a model of
a real vehicle.

## Reference run

With the default seed the vehicle reaches 10 m after about 15 s, holds
within 0.25 m of the target while holding (checked by the tests for seeds
1, 2 and 3), then surfaces; the whole mission takes about 55 s of
simulated time.
