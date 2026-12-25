"""Replay flights through the C flight software and measure its error against the truth."""
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

import bridge
import jsbsim_env
import sensor_model
from sensor_model import DT, Fault

# The design was tuned with noise seeds 0 to 9. Tests and reports use only these new ones.
TEST_SEEDS = range(101, 111)
SETTLED_S = 10.0

# name -> (flight profile, sensor faults)
SCENARIOS = {
    "scripted": ("scripted", ()),
    "accel_missing": ("scripted", (Fault("accel", "missing", 20, 30),)),
    "mag_missing": ("scripted", (Fault("mag", "missing", 15, 45),)),
    "accel_stuck": ("scripted", (Fault("accel", "stuck", 12, 32),)),
    "mag_stuck": ("scripted", (Fault("mag", "stuck", 12, 32),)),
    "gyro_missing": ("scripted", (Fault("gyro", "missing", 3, 5),)),
    "gyro_stuck": ("scripted", (Fault("gyro", "stuck", 3, 5),)),
    "gyro_nan": ("scripted", (Fault("gyro", "nan", 3, 5),)),
    "gyro_short_gap": ("scripted", (Fault("gyro", "missing", 15, 15.05),)),
    "turn_10deg": ("turn_10deg", ()),
    "turn_20deg": ("turn_20deg", ()),
    "turn_3deg": ("turn_3deg", ()),
    "turn_4deg": ("turn_4deg", ()),
    "turn_5deg": ("turn_5deg", ()),
    "unseen": ("unseen", ()),
}


@dataclass(frozen=True)
class Run:
    time: np.ndarray  # s
    q: np.ndarray
    euler: np.ndarray  # estimated roll, pitch, heading, rad
    error: np.ndarray  # estimated minus true roll, pitch, heading, deg
    bias_error: np.ndarray  # deg/s
    status: np.ndarray

    @property
    def tilt(self):
        """The larger of the roll and pitch error, deg."""
        return np.abs(self.error[:, :2]).max(axis=1)

    @property
    def heading(self):
        return np.abs(self.error[:, 2])

    @property
    def valid(self):
        return (self.status & bridge.VALID) != 0

    @property
    def settled(self):
        return self.time >= SETTLED_S


def truth_array(rows):
    names = list(rows[0])
    return np.array([tuple(r.values()) for r in rows], dtype=[(n, float) for n in names])


@lru_cache(maxsize=None)
def truth(profile):
    return truth_array(jsbsim_env.fly(profile)[0])


def euler_from_quat(q):
    w, x, y, z = q.astype(float).T
    return np.column_stack([
        np.arctan2(2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
        np.arcsin(np.clip(2 * (w * y - x * z), -1, 1)),
        np.arctan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z)),
    ])


@lru_cache(maxsize=None)
def run(scenario, seed):
    profile, faults = SCENARIOS[scenario]
    log = truth(profile)
    samples, true_bias = sensor_model.simulate(log, seed, faults)
    q, bias, status = bridge.run_filter(samples, sensor_model.DECLINATION)
    euler = euler_from_quat(q)
    true_euler = np.column_stack([log[c] for c in ("phi_rad", "theta_rad", "psi_rad")])
    error = np.degrees((euler - true_euler + np.pi) % (2 * np.pi) - np.pi)
    return Run(log["time_s"], q, euler, error, np.degrees(bias - true_bias), status)


def runs(scenario):
    return [run(scenario, seed) for seed in TEST_SEEDS]


def first_time(run_, condition, after=0.0):
    """Time from `after` until condition first holds, or infinity."""
    hits = np.flatnonzero(condition & (run_.time >= after - DT / 2))
    return run_.time[hits[0]] - after if len(hits) else np.inf


def summary(scenario):
    """Worst sample of the worst run, after settling."""
    all_runs = runs(scenario)
    return {
        "tilt_max": max(r.tilt[r.settled].max() for r in all_runs),
        "tilt_rms": max(np.sqrt((r.tilt[r.settled] ** 2).mean()) for r in all_runs),
        "heading_max": max(r.heading[r.settled].max() for r in all_runs),
        "always_valid": all(r.valid[r.settled].all() for r in all_runs),
    }


if __name__ == "__main__":
    print(f"{'worst of 10 runs':16s} tilt max  tilt RMS  heading max (deg)  always valid")
    for name in SCENARIOS:
        s = summary(name)
        print(f"{name:16s} {s['tilt_max']:8.2f} {s['tilt_rms']:9.2f} {s['heading_max']:12.2f}"
              f"{'yes' if s['always_valid'] else 'no':>20s}")
