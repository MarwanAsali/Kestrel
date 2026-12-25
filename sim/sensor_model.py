"""Turn a truth log into the readings of imperfect sensors.

The error sizes are typical of low-cost MEMS parts. They are assumptions, listed in
docs/SDD.md, not data for a specific part.
"""
from dataclasses import dataclass

import numpy as np

GYRO_NOISE = 0.0025  # rad/s, each sample
GYRO_BIAS = np.radians(1.0)  # rad/s on each axis, random sign
GYRO_BIAS_DRIFT = 1e-5  # rad/s per square root of a second
ACCEL_NOISE = 0.05  # m/s^2, each sample
ACCEL_BIAS = 0.05  # m/s^2 on each axis, random sign
MAG_NOISE = 0.5  # uT, each sample and axis

FIELD_UT = 50.0
FIELD_DIP = np.radians(65.0)  # below the horizon
DECLINATION = 0.0  # rad, east positive

STEPS_PER_MAG = 10  # magnetometer at 10 Hz, everything else at 100 Hz
DT = 0.01

# Columns of the sample array, as hal/hal_sim.c expects them
FIRST_COLUMN = {"gyro": 0, "accel": 4, "mag": 8}


@dataclass(frozen=True)
class Fault:
    """A sensor problem from start to end (s).

    kind: "missing" (no reading arrives), "stuck" (the reading freezes) or "nan".
    """
    sensor: str
    kind: str
    start: float
    end: float


def body_to_ned(phi, theta, psi):
    """Rotation matrices, shape (n, 3, 3), from Euler angles."""
    cf, sf, ct, st, cp, sp = (f(a) for a in (phi, theta, psi) for f in (np.cos, np.sin))
    return np.moveaxis(np.array([
        [ct * cp, sf * st * cp - cf * sp, cf * st * cp + sf * sp],
        [ct * sp, sf * st * sp + cf * cp, cf * st * sp - sf * cp],
        [-st, sf * ct, cf * ct],
    ]), -1, 0)


def simulate(log, seed, faults=()):
    """Returns (samples, true gyro bias), one row per log row."""
    rng = np.random.default_rng(seed)
    n = len(log)

    def noise(sigma):
        return rng.normal(0.0, sigma, (n, 3))

    bias = GYRO_BIAS * rng.choice([-1, 1], 3)
    bias = bias + np.cumsum(noise(GYRO_BIAS_DRIFT * np.sqrt(DT)), axis=0)
    rates = np.column_stack([log[c] for c in ("p_rad_s", "q_rad_s", "r_rad_s")])
    force = np.column_stack([log[c] for c in ("fx_m_s2", "fy_m_s2", "fz_m_s2")])
    field_ned = FIELD_UT * np.array([np.cos(FIELD_DIP) * np.cos(DECLINATION),
                                     np.cos(FIELD_DIP) * np.sin(DECLINATION),
                                     np.sin(FIELD_DIP)])
    rotation = body_to_ned(log["phi_rad"], log["theta_rad"], log["psi_rad"])

    samples = np.zeros((n, 12), dtype=np.float32)
    samples[:, 0:3] = rates + bias + noise(GYRO_NOISE)
    samples[:, 4:7] = force + ACCEL_BIAS * rng.choice([-1, 1], 3) + noise(ACCEL_NOISE)
    samples[:, 8:11] = np.einsum("nji,j->ni", rotation, field_ned) + noise(MAG_NOISE)
    samples[:, [3, 7]] = 1.0
    samples[::STEPS_PER_MAG, 11] = 1.0

    for fault in faults:
        first, last = round(fault.start / DT), round(fault.end / DT)
        column = FIRST_COLUMN[fault.sensor]
        reading = samples[first:last, column:column + 3]
        if fault.kind == "missing":
            samples[first:last, column + 3] = 0.0
        elif fault.kind == "stuck":
            reading[:] = reading[0].copy()
        elif fault.kind == "nan":
            reading[:] = np.nan
        else:
            raise ValueError(f"unknown fault kind {fault.kind!r}")
    return samples, bias
