# Kestrel

A C99 attitude estimator (quaternion EKF) for a civil light aircraft, tested on a laptop
against the JSBSim Cessna 172 model. Software only, no hardware.

> **Honesty statement.** This is a personal learning project. It is not certified, not
> independently verified, and not for use on a real aircraft. It follows a DO-178C-inspired
> workflow, for practice only.

## Status

Project setup. The estimator is not written yet.

## Results

None yet. Every number that appears here will come from a script or CI run in this repo.

## How to run it

    make venv    # once: local Python environment with pinned versions
    make build   # compile the C code
    make test    # C tests, C tests with sanitizers, Python tests
    make sim     # fly the scripted flight, write logs/flight.csv and logs/flight.png

With Docker, `make docker-test` and so on run the same commands in the pinned image.

## Layout

| Path | Contents |
|---|---|
| `fsw/` | pure C99 flight software |
| `hal/` | the only seam between flight software and the outside |
| `sim/` | Python: JSBSim run, sensor model, C bridge, plots |
| `tests/` | `unit/` (C) and `replay/` (pytest) |
| `docs/` | requirements, design, trace matrix |
| `tools/` | requirement trace script |
| `logs/` | generated output, git-ignored |

## Licence

MIT, see [LICENSE](LICENSE).
