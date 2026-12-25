"""Fly JSBSim's Cessna 172 through a flight profile and log the truth to CSV.

This is the only place where JSBSim's units (feet) are converted to SI.

The main profile, "scripted", lasts 60 s:
     0 - 10 s  level
    10 - 20 s  gentle roll left and back
    20 - 30 s  gentle roll right and back
    30 - 40 s  pitch up and back
    40 - 50 s  pitch down and back
    50 - 60 s  level

PROFILES below lists the others. A small feedback loop here tracks the wanted roll and pitch.
It is test equipment to keep the aircraft from drifting away, not part of the flight software.
"""
import argparse
import csv
import math
import os
from pathlib import Path

import jsbsim

M_PER_FT = 0.3048  # exact, by definition of the foot

RATE_HZ = 100

ALTITUDE_FT = 4000.0
AIRSPEED_KT = 100.0
# East, not north: near north the heading jumps between 0 and 2*pi.
HEADING_DEG = 90.0
# JSBSim defaults to the equator, where Earth's rotation lowers the accelerometer reading to
# 9.77 m/s^2 in this flight. At 45 degrees north it is 9.80, close to the usual 9.81.
LATITUDE_DEG = 45.0

ROLL_PEAK_RAD = math.radians(15.0)
PITCH_PEAK_RAD = math.radians(5.0)

# Feedback gains, chosen by trial. Roll: normalised aileron per rad and per rad/s.
# Pitch: elevator angle in rad per rad and per rad/s.
KP_ROLL, KD_ROLL = 3.0, 0.5
KP_PITCH, KD_PITCH = 3.0, 0.8

# From c172x.xml, <channel name="Pitch">. The elevator actuator has backlash 0.05 rad wide, so
# from trim, stick movements smaller than half of that do nothing at all.
ELEVATOR_BACKLASH_HALF_RAD = 0.025
ELEVATOR_RAD_PER_CMD = 23 * 0.01745  # elevator angle at full positive command


def elevator_command(wanted_rad, actual_rad, trim_rad, trim_cmd):
    """Stick command that moves the elevator to wanted_rad, taking up the backlash first.

    The slack term is proportional within 0.002 rad of the target so it does not chatter.
    """
    slack = max(-1.0, min(1.0, (wanted_rad - actual_rad) / 0.002)) * ELEVATOR_BACKLASH_HALF_RAD
    return trim_cmd + (wanted_rad - trim_rad + slack) / ELEVATOR_RAD_PER_CMD


# CSV column -> (JSBSim property, factor to SI)
COLUMNS = {
    "phi_rad": ("attitude/phi-rad", 1.0),
    "theta_rad": ("attitude/theta-rad", 1.0),
    "psi_rad": ("attitude/psi-rad", 1.0),
    "p_rad_s": ("velocities/p-rad_sec", 1.0),
    "q_rad_s": ("velocities/q-rad_sec", 1.0),
    "r_rad_s": ("velocities/r-rad_sec", 1.0),
    # Specific force in body axes, measured at the pilot station (not the centre of gravity).
    "fx_m_s2": ("accelerations/a-pilot-x-ft_sec2", M_PER_FT),
    "fy_m_s2": ("accelerations/a-pilot-y-ft_sec2", M_PER_FT),
    "fz_m_s2": ("accelerations/a-pilot-z-ft_sec2", M_PER_FT),
}


def bump(t, start, length):
    """Smooth 0 -> 1 -> 0 pulse over [start, start + length], zero elsewhere."""
    if not start <= t <= start + length:
        return 0.0
    return 0.5 * (1.0 - math.cos(2.0 * math.pi * (t - start) / length))


def hold(t, start, end, ramp):
    """Smooth 0 -> 1, stay at 1, then 1 -> 0. The ramps lie inside [start, end]."""
    if not start < t < end:
        return 0.0
    edge = min(t - start, end - t, ramp) / ramp
    return 0.5 * (1.0 - math.cos(math.pi * edge))


# Each profile gives the wanted (roll, pitch) in rad at time t, relative to trim.
# Right and up are positive.

def scripted(t):
    roll = ROLL_PEAK_RAD * (bump(t, 20, 10) - bump(t, 10, 10))
    pitch = PITCH_PEAK_RAD * (bump(t, 30, 10) - bump(t, 40, 10))
    return roll, pitch


def steady_turn(bank_deg):
    """10 s level, a right turn held at bank_deg for 60 s, 10 s level, with 5 s ramps."""
    return lambda t: (math.radians(bank_deg) * hold(t, 10, 80, 5), 0.0)


def unseen(t):
    """Never used to tune the filter: a steep climbing turn, a shallow descending turn the
    other way, then quick wing rocking. Do not tune the filter on it."""
    roll = (25.0 * hold(t, 12, 34, 4) - 12.0 * hold(t, 38, 58, 4)
            + 10.0 * math.sin(2.0 * math.pi * (t - 60) / 4) * hold(t, 60, 74, 2))
    pitch = 3.0 * hold(t, 15, 31, 3) - 4.0 * hold(t, 40, 56, 4)
    return math.radians(roll), math.radians(pitch)


# name -> (duration in s, wanted attitude)
PROFILES = {
    "scripted": (60, scripted),
    "unseen": (90, unseen),
    **{f"turn_{bank}deg": (90, steady_turn(bank)) for bank in (3, 4, 5, 10, 20)},
}


def make_trimmed_c172():
    fdm = jsbsim.FGFDMExec(None)
    fdm.set_debug_level(0)
    if not fdm.load_model("c172x"):
        raise RuntimeError("JSBSim could not load c172x")
    # c172x wants to write its own JSBout172B.csv into the current folder. disable_output()
    # is not enough: run_ic() still writes the first row, so send that to the null device.
    fdm.set_output_filename(0, os.devnull)
    fdm.disable_output()
    fdm.set_dt(1.0 / RATE_HZ)
    # Latitude must come first: setting it later makes JSBSim change the airspeed.
    fdm["ic/lat-geod-deg"] = LATITUDE_DEG
    fdm["ic/h-sl-ft"] = ALTITUDE_FT
    fdm["ic/vc-kts"] = AIRSPEED_KT
    fdm["ic/psi-true-deg"] = HEADING_DEG
    fdm["ic/gamma-deg"] = 0.0
    if not fdm.run_ic():
        raise RuntimeError("JSBSim rejected the initial conditions")
    fdm["propulsion/set-running"] = -1  # all engines
    fdm["simulation/do_simple_trim"] = 1  # full trim; JSBSim raises if it fails
    altitude, airspeed = fdm["position/h-sl-ft"], fdm["velocities/vc-kts"]
    if abs(altitude - ALTITUDE_FT) > 1.0 or abs(airspeed - AIRSPEED_KT) > 0.1:
        raise RuntimeError(f"trimmed at {altitude:.1f} ft, {airspeed:.2f} kt instead")
    return fdm


def fly(profile="scripted"):
    """Run one flight profile. Returns (rows, fdm): one dict per 100 Hz sample, and the end state."""
    duration_s, wanted_attitude = PROFILES[profile]
    steps = duration_s * RATE_HZ
    fdm = make_trimmed_c172()
    phi_trim = fdm["attitude/phi-rad"]
    theta_trim = fdm["attitude/theta-rad"]
    aileron_trim = fdm["fcs/aileron-cmd-norm"]
    elevator_trim = fdm["fcs/elevator-cmd-norm"]
    elevator_trim_rad = fdm["fcs/elevator-pos-rad"]

    rows = []
    for i in range(steps + 1):
        t = i / RATE_HZ
        row = {"time_s": t}
        for name, (prop, to_si) in COLUMNS.items():
            row[name] = fdm[prop] * to_si
        rows.append(row)

        roll, pitch = wanted_attitude(t)
        roll_error = phi_trim + roll - row["phi_rad"]
        pitch_error = theta_trim + pitch - row["theta_rad"]
        # Positive aileron rolls right. Positive elevator pitches DOWN, hence the minus.
        fdm["fcs/aileron-cmd-norm"] = (
            aileron_trim + KP_ROLL * roll_error - KD_ROLL * row["p_rad_s"])
        elevator_rad = elevator_trim_rad - (KP_PITCH * pitch_error - KD_PITCH * row["q_rad_s"])
        fdm["fcs/elevator-cmd-norm"] = elevator_command(
            elevator_rad, fdm["fcs/elevator-pos-rad"], elevator_trim_rad, elevator_trim)
        if i < steps and not fdm.run():
            raise RuntimeError(f"JSBSim stopped at t = {t} s")
    return rows, fdm


def write_csv(rows, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({k: f"{v:.9g}" for k, v in row.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--profile", default="scripted", choices=PROFILES)
    parser.add_argument("--out", default="logs/flight.csv")
    args = parser.parse_args()

    rows, fdm = fly(args.profile)
    write_csv(rows, args.out)
    print(f"wrote {len(rows)} samples to {args.out}")
    print(f"end of flight: t = {fdm.get_sim_time():.2f} s, "
          f"altitude {fdm['position/h-sl-ft'] * M_PER_FT:.1f} m "
          f"(start {ALTITUDE_FT * M_PER_FT:.1f} m), "
          f"airspeed {fdm['velocities/vc-kts']:.1f} kt")


if __name__ == "__main__":
    main()
