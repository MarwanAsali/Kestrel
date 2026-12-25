# Software Requirements

Status: approved for v0.1.

IDs: `HLR-001` for high level, `LLR-001` for low level. Every test names the requirement it
checks, and `tools/trace.py` builds the matrix.

## Terms

- **Tilt error**: the larger of the roll error and the pitch error, against JSBSim truth.
- **Settled**: from 10 s after the start of the log to the end.
- **Scripted flight**: the 60 s flight in `sim/jsbsim_env.py`.
- **Limits apply to the worst sample of the worst run**, over 10 runs with different fixed
  noise seeds, using the sensor errors in `docs/SDD.md`. RMS limits apply to each run.

**Where the accuracy limits come from:** results of a Python prototype of this design, plus some
margin. They do not come from an aviation standard.

## High level

| ID | Requirement | Pass/fail limit | Reason |
|---|---|---|---|
| HLR-001 | In the scripted flight, settled roll and pitch shall match the truth. | tilt error at most 4.5 deg, and at most 1.5 deg RMS | This is the main job of the unit. |
| HLR-002 | In the scripted flight, settled heading shall match the truth. | at most 9 deg | Heading depends on tilt through the steep magnetic field, so its limit is about twice the tilt limit. |
| HLR-003 | The filter shall estimate a constant gyro bias of up to 1 deg/s on each axis. | within 0.1 deg/s on every axis at 60 s | An unknown bias becomes a growing attitude error whenever a sensor drops out. |
| HLR-004 | From level flight, the filter shall start by itself and report a valid attitude. | valid within 1.1 s; at that moment tilt error at most 1.5 deg, heading at most 3 deg | It has to start without being told its attitude. |
| HLR-005 | The filter shall ride through missing data: accelerometer for 10 s, or magnetometer for 30 s. | tilt error at most 4.5 deg, heading at most 9 deg, stays valid | One lost aiding sensor must not lose the attitude. |
| HLR-006 | The filter shall detect a stuck accelerometer or magnetometer and stop using it. | flagged within 0.2 s (accelerometer) or 1.0 s (magnetometer); over a 20 s fault, tilt error at most 6 deg, heading at most 12 deg | A frozen sensor looks healthy, so it is more dangerous than a missing one. |
| HLR-007 | If gyro data is missing or stuck, the filter shall report the attitude as invalid. | within 0.2 s of the fault, and valid again within 1.5 s of good data returning in level flight | Without gyros there is no attitude, and a wrong one must never look valid. |
| HLR-008 | In coordinated turns at 10 deg and at 20 deg of bank, 60 s each, attitude shall stay accurate. | tilt error at most 4 deg, heading at most 6 deg | The accelerometer reads "level" in such a turn, which is the classic failure of this type of filter. |
| HLR-009 | The recorded truth data shall be fit to test against. | 100 Hz with no gaps; level specific force within 0.2 m/s^2 of [0, 0, -9.81]; attitude change matches body rates within 0.001 rad/s | Errors measured against bad truth data mean nothing. |

## Low level

| ID | Requirement | Pass/fail limit | Reason |
|---|---|---|---|
| LLR-001 | Quaternion normalize, multiply and rotate shall match hand-worked results. | within 1e-6, or 1e-5 for values near 10 | Every attitude calculation is built on these three. |
| LLR-002 | Bad numbers shall never reach the output: NaN, infinity or a zero-length quaternion on any input. | every output finite, and quaternion norm within 1e-5 of 1, after every step | One NaN would otherwise spread through the filter and stay for good. |
| LLR-003 | The software shall build as C99 with 32-bit IEEE floats and the pinned tools. | zero compiler warnings, zero sanitizer reports | Results are only repeatable on a known toolchain. |
