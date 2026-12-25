"""Replay tests: JSBSim truth -> simulated sensors -> C flight software -> error.

Limits are the ones in docs/SRS.md. They apply to the worst of 10 runs, with noise seeds that
were not used to tune the filter.
"""
import numpy as np
import pytest

import bridge
import replay
from replay import SCENARIOS, TEST_SEEDS, runs, summary

FAULT_START = 3.0  # of the gyro faults, s
FAULT_END = 5.0


def test_scripted_flight_tilt():
    """@verifies HLR-001"""
    result = summary("scripted")
    assert result["tilt_max"] <= 4.5
    assert result["tilt_rms"] <= 1.5


def test_scripted_flight_heading():
    """@verifies HLR-002"""
    assert summary("scripted")["heading_max"] <= 9.0


def test_gyro_bias_is_learned():
    """@verifies HLR-003"""
    for run in runs("scripted"):
        assert run.time[-1] == 60.0
        assert np.abs(run.bias_error[-1]).max() <= 0.1


def test_start_up():
    """@verifies HLR-004"""
    for run in runs("scripted"):
        first = np.flatnonzero(run.valid)[0]
        assert run.time[first] <= 1.1
        assert run.tilt[first] <= 1.5
        assert run.heading[first] <= 3.0


@pytest.mark.parametrize("scenario", ["accel_missing", "mag_missing"])
def test_missing_data(scenario):
    """@verifies HLR-005"""
    result = summary(scenario)
    assert result["tilt_max"] <= 4.5
    assert result["heading_max"] <= 9.0
    assert result["always_valid"]


@pytest.mark.parametrize("scenario, flag, limit", [
    ("accel_stuck", bridge.ACCEL_STUCK, 0.2), ("mag_stuck", bridge.MAG_STUCK, 1.0)])
def test_stuck_sensor(scenario, flag, limit):
    """@verifies HLR-006"""
    fault = SCENARIOS[scenario][1][0]
    assert fault.end - fault.start == 20
    for run in runs(scenario):
        flagged = (run.status & flag) != 0
        assert not flagged[run.time < fault.start].any()  # no false alarm
        delay = replay.first_time(run, flagged, fault.start)
        assert delay <= limit
        during = (run.time >= fault.start + delay) & (run.time < fault.end - 0.005)
        assert flagged[during].all()
    result = summary(scenario)
    assert result["tilt_max"] <= 6.0
    assert result["heading_max"] <= 12.0


@pytest.mark.parametrize("scenario", ["gyro_missing", "gyro_stuck", "gyro_nan"])
def test_gyro_loss(scenario):
    """@verifies HLR-007"""
    for run in runs(scenario):
        assert run.valid[(run.time > 1.1) & (run.time < FAULT_START - 0.005)].all()
        invalid_after = replay.first_time(run, ~run.valid, FAULT_START)
        assert invalid_after <= 0.2
        gone = (run.time >= FAULT_START + invalid_after) & (run.time < FAULT_END - 0.005)
        assert not run.valid[gone].any()
        assert replay.first_time(run, run.valid, FAULT_END) <= 1.5


def test_short_gyro_gap_is_bridged():
    """@verifies HLR-007"""
    assert summary("gyro_short_gap")["always_valid"]


@pytest.mark.parametrize("scenario", ["turn_10deg", "turn_20deg"])
def test_steady_turn(scenario):
    """@verifies HLR-008"""
    result = summary(scenario)
    assert result["tilt_max"] <= 4.0
    assert result["heading_max"] <= 6.0


@pytest.mark.parametrize("scenario", SCENARIOS)
def test_output_is_always_a_unit_quaternion(scenario):
    """@verifies LLR-002"""
    for run in runs(scenario):
        assert np.isfinite(run.q).all() and np.isfinite(run.bias_error).all()
        assert np.abs(np.linalg.norm(run.q.astype(float), axis=1) - 1).max() <= 1e-5


def test_seeds_are_not_the_tuning_seeds():
    """@no-requirement keeps the results honest: seeds 0 to 9 were used for tuning"""
    assert len(TEST_SEEDS) == 10
    assert not set(TEST_SEEDS) & set(range(10))


@pytest.mark.parametrize("scenario", ["turn_3deg", "turn_4deg", "turn_5deg"])
def test_gentle_turn_is_measured(scenario, record_property):
    """@no-requirement known limitation: the error has no limit, and is reported in the README

    What is checked is the uncomfortable part: the attitude is wrong but still marked valid.
    If this ever changes, the README must change too.
    """
    result = summary(scenario)
    record_property("tilt_max_deg", result["tilt_max"])
    record_property("heading_max_deg", result["heading_max"])
    print(f"{scenario}: tilt {result['tilt_max']:.1f} deg, heading {result['heading_max']:.1f} deg")
    assert result["always_valid"]


def test_unseen_flight_is_measured(record_property):
    """@no-requirement a flight never used for tuning, reported as measured, with no limit"""
    result = summary("unseen")
    record_property("tilt_max_deg", result["tilt_max"])
    record_property("heading_max_deg", result["heading_max"])
    print(f"unseen: tilt {result['tilt_max']:.1f} deg, heading {result['heading_max']:.1f} deg")
