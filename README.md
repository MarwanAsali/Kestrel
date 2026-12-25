# Kestrel

[![CI](https://github.com/MarwanAsali/Kestrel/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/MarwanAsali/Kestrel/actions/workflows/ci.yml)

A C99 attitude estimator for a civil light aircraft: it works out roll, pitch and heading from
noisy, imperfect sensors. It is a 7-state extended Kalman filter, tested on a laptop against the
JSBSim Cessna 172 model. Software only, no hardware.

> **Honesty statement.** This is a personal project. It is not certified, not independently
> verified, and not for use on a real aircraft. It follows a DO-178C-inspired workflow, for
> practice only.

![Scripted flight, estimate against truth](docs/img/scripted.png)

## How it works

1. **JSBSim** flies a Cessna 172 and records the true attitude (`sim/jsbsim_env.py`).
2. **A sensor model** adds noise, bias and faults (`sim/sensor_model.py`).
3. **The C flight software** in `fsw/` estimates the attitude from those readings only.
4. **The tests** compare the estimate with the truth.

The C code uses 32-bit floats, no dynamic memory and no OS calls. The design is explained in
[docs/SDD.md](docs/SDD.md).

## Results

Each number is the worst sample of the worst of 10 runs with different sensor noise, after 10 s
of settling. The noise seeds were not used for tuning. Tilt error is the larger of the roll and
pitch errors.

The limits are the ones in [docs/SRS.md](docs/SRS.md). They come from prototype results plus
some margin, not from an aviation standard.

<!-- results -->

| Requirement | Case | Worst tilt error | Limit | Worst heading error | Limit |
|---|---|---|---|---|---|
| HLR-001, 002 | Scripted flight | 3.9 deg | 4.5 deg | 8.0 deg | 9.0 deg |
| HLR-005 | Accelerometer missing for 10 s | 3.9 deg | 4.5 deg | 8.0 deg | 9.0 deg |
| HLR-005 | Magnetometer missing for 30 s | 3.8 deg | 4.5 deg | 8.4 deg | 9.0 deg |
| HLR-006 | Accelerometer stuck for 20 s | 5.3 deg | 6.0 deg | 11.0 deg | 12.0 deg |
| HLR-006 | Magnetometer stuck for 20 s | 3.7 deg | 6.0 deg | 7.8 deg | 12.0 deg |
| HLR-008 | 60 s turn at 10 deg of bank | 2.1 deg | 4.0 deg | 4.7 deg | 6.0 deg |
| HLR-008 | 60 s turn at 20 deg of bank | 1.3 deg | 4.0 deg | 2.4 deg | 6.0 deg |

| Requirement | Measured | Worst result | Limit |
|---|---|---|---|
| HLR-001 | RMS tilt error, scripted flight | 1.47 deg | 1.5 deg |
| HLR-003 | Gyro bias error at 60 s | 0.020 deg/s | 0.1 deg/s |
| HLR-004 | Time to first valid attitude | 0.99 s | 1.1 s |
| HLR-004 | Tilt error at that moment | 0.33 deg | 1.5 deg |
| HLR-004 | Heading error at that moment | 0.90 deg | 3 deg |
| HLR-006 | Time to flag a stuck accelerometer | 0.09 s | 0.2 s |
| HLR-006 | Time to flag a stuck magnetometer | 0.40 s | 1.0 s |
| HLR-007 | Time to report invalid after gyro loss | 0.09 s | 0.2 s |
| HLR-007 | Time to be valid again once the gyro is back | 0.99 s | 1.5 s |

<!-- /results -->

One flight was never used for tuning and has no limit. This is its result as measured:

<!-- unseen -->

| Flight never used for tuning | Worst tilt error | RMS tilt error | Worst heading error |
|---|---|---|---|
| Steep climbing turn, shallow descending turn, wing rocking (90 s) | 1.4 deg | 0.7 deg | 2.2 deg |

<!-- /unseen -->

`make results` runs everything again and rewrites these tables and plots.

## Known limitations

**Long, gentle turns fool the filter, and it does not know it.** In a coordinated turn the
accelerometer reads "level". The filter ignores it once it notices the turn, but around 3 to
5 deg of bank the turn is too slow to notice. The error then grows while the attitude is still
reported as valid:

<!-- gentle -->

| 60 s turn at | Worst tilt error | Worst heading error | Still reported as valid |
|---|---|---|---|
| 3 deg of bank | 6.3 deg | 6.6 deg | yes |
| 4 deg of bank | 9.8 deg | 20.1 deg | yes |
| 5 deg of bank | 6.5 deg | 11.3 deg | yes |

<!-- /gentle -->

![Error in steady turns](docs/img/turns.png)

This is accepted for v0.1. See [Future work](#future-work).

Also:

- The sensor errors are typical values for low-cost parts, not data for a specific part.
  Magnetic disturbances, temperature effects and vibration are not simulated.
- Specific force is measured at the pilot station, not the centre of gravity.
- Slowing down or speeding up without rotating also misleads the accelerometer. This causes the
  largest error in the scripted flight, just after 35 s in the first plot.
- A gyro reading that is finite but far too large is not rejected.
- The filter must start in level flight, and it needs a working magnetometer to start.
- Everything runs on a laptop. Timing on a real processor has not been measured.

## Future work

- **Airspeed or GPS aiding.** Either one lets the filter work out the sideways acceleration of a
  turn and remove it from the accelerometer reading. That targets the gentle-turn limitation
  above.

## How to run it

    make venv      # once: local Python environment with pinned versions
    make test      # C tests, C tests with sanitizers, replay tests, requirement tracing
    make results   # run all scenarios, update the tables and plots above
    make sim       # fly the scripted flight, write logs/flight.csv and logs/flight.png

With Docker, `make docker-test` and so on run the same commands in the pinned image.

## Layout

| Path | Contents |
|---|---|
| `fsw/` | the flight software: maths, filter, sensor checks |
| `hal/` | the only seam between the flight software and the outside |
| `sim/` | Python: flights, sensor model, C bridge, replay, plots |
| `tests/` | `unit/` (C, Unity) and `replay/` (pytest) |
| `docs/` | [requirements](docs/SRS.md), [design](docs/SDD.md), [trace matrix](docs/trace_matrix.md) |
| `tools/` | requirement tracing |
| `logs/` | generated output, git-ignored |

## Licence

MIT, see [LICENSE](LICENSE). Unity, in `tests/unit/unity/`, has its own MIT licence.
