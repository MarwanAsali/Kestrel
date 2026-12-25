"""Checks on the simulated flight log: is it sane enough to test a filter against?

Every test here is "@verifies TBD": there are no requirements yet.
"""
import numpy as np
import pytest

import plots

G = 9.81


def between(log, start, end):
    return log[(log["time_s"] >= start) & (log["time_s"] <= end)]


def stack(log, *names):
    return np.column_stack([log[n] for n in names])


def rates(log):
    return stack(log, "p_rad_s", "q_rad_s", "r_rad_s")


def specific_force(log):
    return stack(log, "fx_m_s2", "fy_m_s2", "fz_m_s2")


def test_log_is_complete(flight):
    """60 s at exactly 100 Hz, no NaN.   @verifies TBD"""
    np.testing.assert_allclose(flight["time_s"], np.arange(6001) / 100, atol=1e-9)
    assert all(np.isfinite(flight[name]).all() for name in flight.dtype.names)


# 0.2 m/s^2 is the reading error from about 1.2 degrees of tilt. Level flight is not exactly
# [0, 0, -9.81] because the aircraft trims slightly nose up, which puts some gravity on x.
@pytest.mark.parametrize("start, end, rate_limit", [(0, 10, 0.001), (55, 60, 0.005)])
def test_level_segments(flight, start, end, rate_limit):
    """Level: specific force about [0, 0, -9.81], body rates near zero.   @verifies TBD"""
    level = between(flight, start, end)
    assert np.abs(specific_force(level) - [0, 0, -G]).max() < 0.2
    assert np.abs(rates(level)).max() < rate_limit


def test_level_specific_force_matches_attitude(flight):
    """Level: specific force is minus gravity, turned into body axes.   @verifies TBD

    Much tighter than the test above, and it catches a swapped axis or a wrong sign.
    """
    level = between(flight, 0, 10)
    phi, theta = level["phi_rad"], level["theta_rad"]
    expected = -G * np.column_stack(
        [-np.sin(theta), np.sin(phi) * np.cos(theta), np.cos(phi) * np.cos(theta)])
    assert np.abs(specific_force(level) - expected).max() < 0.03


def test_attitude_rate_matches_body_rates(flight):
    """Whole flight: the change in attitude agrees with p, q, r.   @verifies TBD"""
    phi, theta, psi = (flight[n] for n in ("phi_rad", "theta_rad", "psi_rad"))
    p, q, r = rates(flight).T
    expected = np.column_stack([
        p + np.tan(theta) * (q * np.sin(phi) + r * np.cos(phi)),
        q * np.cos(phi) - r * np.sin(phi),
        (q * np.sin(phi) + r * np.cos(phi)) / np.cos(theta),
    ])
    measured = np.gradient(np.column_stack([phi, theta, psi]), 0.01, axis=0)
    assert np.abs(measured - expected)[1:-1].max() < 0.001


def test_flight_follows_the_script(flight):
    """Rolls left then right about 15 deg, pitches up then down about 5.   @verifies TBD"""
    roll = np.degrees(flight["phi_rad"] - flight["phi_rad"][0])
    pitch = np.degrees(flight["theta_rad"] - flight["theta_rad"][0])
    t = flight["time_s"]
    assert roll[(t > 10) & (t < 20)].min() == pytest.approx(-15, abs=1)
    assert roll[(t > 20) & (t < 30)].max() == pytest.approx(15, abs=1)
    assert pitch[(t > 30) & (t < 40)].max() == pytest.approx(5, abs=1)
    assert pitch[(t > 40) & (t < 50)].min() == pytest.approx(-5, abs=1)
    assert np.abs(roll).max() < 16 and np.abs(pitch).max() < 6


def test_plot_is_written(flight, tmp_path):
    """@verifies TBD"""
    out = tmp_path / "flight.png"
    plots.plot_flight(flight, out)
    assert out.read_bytes().startswith(b"\x89PNG")
