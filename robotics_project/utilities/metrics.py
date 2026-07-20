"""Performance-metric computations.

Purpose
-------
Pure functions that turn logged time-series into the scalar metrics reported in the
technical report: tracking RMSE, pixel error, pose error, synchronization error,
detection/success rates, effective FPS, execution time and a simple energy proxy.

Energy model
------------
A torque-free-dynamics proxy is used (no contact/gravity model in the offline
analysis): ``tau_i ~ I * qdd_i`` and ``E = sum_t sum_i (I qdd_i)^2 dt``. It is a
relative measure for *comparing* trajectories, not an absolute joule figure.
"""

from __future__ import annotations

from typing import Sequence

import numpy as np


def rmse(error_series: Sequence[float]) -> float:
    """Root-mean-square of an error time-series."""
    e = np.asarray(error_series, dtype=float)
    if e.size == 0:
        return float("nan")
    return float(np.sqrt(np.mean(e ** 2)))


def max_abs(series: Sequence[float]) -> float:
    s = np.asarray(series, dtype=float)
    return float(np.max(np.abs(s))) if s.size else float("nan")


def trajectory_energy(qdd: np.ndarray, dt: float, inertia: float = 1.0) -> float:
    """Energy proxy ``sum (I qdd)^2 dt`` summed over joints and time."""
    qdd = np.asarray(qdd, dtype=float)
    return float(np.sum((inertia * qdd) ** 2) * dt)


def peak_velocity(qd: np.ndarray) -> float:
    return float(np.max(np.abs(np.asarray(qd, dtype=float)))) if np.size(qd) else float("nan")


def peak_acceleration(qdd: np.ndarray) -> float:
    return float(np.max(np.abs(np.asarray(qdd, dtype=float)))) if np.size(qdd) else float("nan")


def detection_rate(detected_flags: Sequence[bool]) -> float:
    f = np.asarray(detected_flags, dtype=bool)
    return float(np.mean(f)) if f.size else 0.0


def effective_fps(n_frames: int, wall_time_s: float) -> float:
    return float(n_frames / wall_time_s) if wall_time_s > 0 else float("nan")


def success_rate(successes: Sequence[bool]) -> float:
    s = np.asarray(successes, dtype=bool)
    return float(np.mean(s)) if s.size else 0.0
