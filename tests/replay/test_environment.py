"""Checks that the installed Python tools are the pinned ones."""
from importlib.metadata import version
from pathlib import Path

import jsbsim

REQUIREMENTS = Path(__file__).parents[2] / "requirements.txt"


def test_installed_versions_match_pins():
    """@verifies LLR-003"""
    lines = [s.strip() for s in REQUIREMENTS.read_text().splitlines()]
    pins = dict(s.split("==") for s in lines if s and not s.startswith("#"))
    assert {"jsbsim", "numpy", "matplotlib", "pytest", "cmake"} <= pins.keys()
    assert {name: version(name) for name in pins} == pins


def test_c172x_ships_with_the_jsbsim_package():
    """@verifies LLR-003"""
    fdm = jsbsim.FGFDMExec(None)
    fdm.set_debug_level(0)
    assert fdm.load_model("c172x")
