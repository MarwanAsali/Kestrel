# Software Design

## Conventions

These apply everywhere in the project. Never mix them.

- Navigation frame is NED (north, east, down). Body frame is x forward, y right, z down.
- SI units in all of our code. JSBSim's feet are converted at the boundary in `sim/`, nowhere
  else.
- Quaternions are scalar-first `[w, x, y, z]`, body-to-NED, unit norm.
- Accelerometer means specific force. Level, unaccelerated flight reads about
  `[0, 0, -9.81]` m/s^2.

## Error handling

- When `quat_normalize` returns false, the caller must treat the attitude as invalid. It must
  never ignore the return value. The quaternion is left unchanged, so it still holds the bad
  input.

## Known limitations

- Logged specific force is measured at the pilot station, not the centre of gravity.
- An accelerometer only shows the gravity direction when the aircraft is not accelerating. See
  "Known limitations of this design" below for what that costs.

## Code structure

| Folder | Job |
|---|---|
| `fsw/math` | vectors, quaternions, 7x7 matrices |
| `fsw/ekf` | the filter maths: prediction and updates |
| `fsw/attitude` | which readings to trust, start-up, status |
| `fsw/app` | one 10 ms step: read, estimate, write |
| `hal` | `hal.h` is the only way in and out; `hal_sim.c` connects it to Python |

Nothing in `fsw/` keeps hidden state: everything lives in one `attitude_t` struct that the caller
owns.

## Simulated flight (`sim/jsbsim_env.py`)

- Truth psi is logged as JSBSim gives it, in [0, 2 pi). The flight heads east so that psi does
  not wrap.
- The flight starts at 45 degrees north. JSBSim models Earth's rotation, so the size of the
  specific force in level flight depends slightly on latitude and heading.
- The elevator in the c172x model has 0.05 rad of backlash. The script's pitch loop takes up
  that slack; without it, small commands do nothing.

## Attitude filter (EKF)

### The idea

Gyros give smooth, fast attitude changes but drift. The accelerometer and magnetometer do not
drift, but are noisy and can be fooled by manoeuvres. The filter follows the gyros and uses the
other two for small corrections. How far it trusts each one comes from the noise values below.

### States

Seven numbers, plus a 7x7 covariance matrix P that says how uncertain they are:

- `q`: attitude quaternion, body-to-NED (4)
- `b`: gyro bias in rad/s (3)

### Start-up

Average the first 100 samples (1 s) of level flight. The accelerometer average gives roll and
pitch, the magnetometer average gives heading, and the bias starts at zero. If the aircraft is
turning or a sensor is bad, start the average again.

### Prediction, every 10 ms

1. Subtract the bias: `w = gyro - b`.
2. Turn the attitude by that rate for one step: `q = q * dq(w * dt)`, then normalize.
3. Leave the bias as it is.
4. Grow the uncertainty: `P = F P F' + Q`. F is how small errors carry over to the next step.
   Q adds the gyro noise and a slow bias drift.

### Accelerometer update, 100 Hz (corrects roll and pitch)

In steady flight, specific force points straight up. The filter compares the measured direction
with the direction its attitude predicts. It skips the update when the sensor must be misleading:

- **size check**: the reading differs from 9.81 by more than 0.5 m/s^2
- **turn check**: the bias-corrected body rate, smoothed over 0.5 s, is above a limit. The limit
  is 0.5 deg/s plus three times the current bias uncertainty, and never more than 2 deg/s. So it
  is loose at start-up, when the bias is unknown, and tight once the bias has been learned. A
  single unsmoothed reading above 2 deg/s also fails.

The size check alone is not enough: in a steady turn below about 18 deg of bank, the size stays
within 0.5 m/s^2 of normal.

### Magnetometer update, 10 Hz (corrects heading)

The filter turns the measured field into NED with its own attitude. The horizontal part should
point to magnetic north, and any angle left over is the error. Declination is a setting.

The field here dips 65 deg, so 1 deg of tilt error causes about 2 deg of heading error. The
update therefore includes how that angle depends on tilt. Ignoring this link made a Python
prototype diverge for some settings.

### Both updates

`K = P H' / (H P H' + R)`, correct `q` and `b` by K times the error, then normalize `q`. P uses
the Joseph form `(I - K H) P (I - K H)' + K R K'`, which keeps it symmetric and positive with
32-bit floats.

The three accelerometer axes are applied one after the other, each as a single number. Their
noise is independent, so this does the same job as one combined update, and it needs a division
instead of a 3x3 matrix inverse.

### Noise values

Typical of low-cost MEMS sensors. They are assumptions, not data for a specific part.

| | Simulated sensor | Used by the filter |
|---|---|---|
| Gyro noise, per sample | 0.0025 rad/s | 0.0025 rad/s |
| Gyro bias | 1 deg/s on each axis, random sign, slow drift | starts at 0 +/- 1 deg/s |
| Accelerometer noise, per sample | 0.05 m/s^2 | 0.1 g |
| Accelerometer bias | 0.05 m/s^2 on each axis, random sign | not estimated |
| Magnetometer noise, per sample | 0.5 uT per axis, field 50 uT | 6 deg of heading |

The filter's accelerometer and magnetometer values are much larger than the sensor noise on
purpose. They also cover aircraft acceleration and tilt coupling, which are not random noise.

### Bad sensor data

| Problem | How it is noticed | What the filter does |
|---|---|---|
| Missing sample, NaN or infinity | valid flag, or the value itself | skip that update |
| Stuck accelerometer or magnetometer | exactly the same reading 10 times (accelerometer) or 5 times (magnetometer) | flag it and skip updates until the reading changes |
| Gyro missing for up to 50 ms | as above | keep the last good rate, stay valid |
| Gyro missing longer, or the same reading 10 times | as above | report invalid, start up again when data is good |
| Broken filter state | `quat_normalize` returns false, or P is not finite | report invalid, start up again |

A status word tells the caller whether the attitude is valid and which sensors are in use.

### Known limitations of this design

- **Very gentle, long turns.** At 100 kt, 0.5 deg/s is about 3 deg of bank. Around and below that
  the turn check does not see the turn reliably, and the accelerometer slowly pulls roll towards
  level, while the attitude is still reported as valid. The README has the measured errors at 3,
  4 and 5 deg of bank.
- **Speed changes without rotation.** At the top of a pitch-up the rotation stops for a moment
  while the aircraft is still slowing down. The accelerometer passes both checks and pulls pitch
  the wrong way by a few degrees. This causes the largest error in the scripted flight.
- **Fewer corrections in manoeuvres.** The tight turn check means the filter relies on the gyros
  alone while the aircraft is manoeuvring.
- **Accelerometer bias** cannot be told apart from tilt. 0.05 m/s^2 costs about 0.3 deg.
- **Magnetic disturbances** (metal, electric currents) are not simulated.
- **Stuck detection** relies on sensor noise making repeated values unlikely. A real sensor with
  coarse steps could repeat a value while healthy.
- **No range check.** A gyro reading that is finite but impossibly large is not rejected.
