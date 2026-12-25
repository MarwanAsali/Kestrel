"""Load the compiled flight software and run it over an array of sensor samples."""
import ctypes
import os
from pathlib import Path

import numpy as np

ROOT = Path(__file__).parents[1]

# Status bits, as in fsw/attitude/attitude.h
VALID, GYRO_FAULT, ACCEL_STUCK, MAG_STUCK, ACCEL_USED, MAG_USED = 1, 2, 4, 8, 16, 32


def load_library():
    folder = Path(os.environ.get("KESTREL_BUILD", ROOT / "build" / "plain"))
    for suffix in (".dylib", ".so"):
        path = folder / f"libkestrel_sim{suffix}"
        if path.exists():
            library = ctypes.CDLL(str(path.resolve()))
            floats = np.ctypeslib.ndpointer(np.float32, ndim=2, flags="C_CONTIGUOUS")
            library.kestrel_replay.argtypes = [floats, floats, ctypes.c_int32, ctypes.c_float]
            library.kestrel_replay.restype = None
            return library
    raise FileNotFoundError(f"no libkestrel_sim in {folder}: run `make build` first")


def run_filter(samples, declination):
    """Returns (q, gyro bias, status), one row per sample."""
    if samples.ndim != 2 or samples.shape[1] != 12:
        raise ValueError(f"expected 12 columns, got shape {samples.shape}")
    samples = np.ascontiguousarray(samples, dtype=np.float32)
    out = np.empty((len(samples), 8), dtype=np.float32)
    load_library().kestrel_replay(samples, out, len(samples), declination)
    return out[:, 0:4], out[:, 4:7], out[:, 7].astype(int)
