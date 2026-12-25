# Software Design

## Conventions

These apply everywhere in the project. Never mix them.

- Navigation frame is NED (north, east, down). Body frame is x forward, y right, z down.
- SI units in all of our code. JSBSim's feet are converted at the boundary in `sim/`, nowhere
  else.
- Quaternions are scalar-first `[w, x, y, z]`, body-to-NED, unit norm.
- Accelerometer means specific force. Level, unaccelerated flight reads about
  `[0, 0, -9.81]` m/s^2.

## Known limitations

- Logged specific force is measured at the pilot station, not the centre of gravity.
- An accelerometer only shows the gravity direction when the aircraft is not accelerating. In
  a sustained coordinated turn it misleads the filter. To be tested and reported.
