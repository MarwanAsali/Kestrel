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
- An accelerometer only shows the gravity direction when the aircraft is not accelerating. In
  a sustained coordinated turn it misleads the filter. To be tested and reported.

## Simulated flight (`sim/jsbsim_env.py`)

- Truth psi is logged as JSBSim gives it, in [0, 2 pi). The flight heads east so that psi does
  not wrap.
- The flight starts at 45 degrees north. JSBSim models Earth's rotation, so the size of the
  specific force in level flight depends slightly on latitude and heading.
- The elevator in the c172x model has 0.05 rad of backlash. The script's pitch loop takes up
  that slack; without it, small commands do nothing.
