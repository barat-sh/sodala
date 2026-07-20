"""Point-to-point trajectory generation in joint or Cartesian space.

Purpose
-------
Turn a start and goal (joint vector or Cartesian position) plus a duration into a
time-sampled trajectory of positions, velocities and accelerations, using one of
the time-scaling profiles from :mod:`planning.interpolators`. Used by Robot A for
the pick-and-place phases (home -> above object -> down -> lift -> transfer).

Inputs / Outputs
----------------
``JointTrajectory.generate()`` -> arrays ``t (N,)``, ``q (N,d)``, ``qd (N,d)``,
``qdd (N,d)``.

Algorithm
---------
Straight-line path in the chosen space parameterised by ``s(t) in [0,1]``::

    x(t)   = x0 + s(t)  (x1 - x0)
    xd(t)  = sd(t)      (x1 - x0)
    xdd(t) = sdd(t)     (x1 - x0)

Limitations
-----------
Cartesian version interpolates position linearly; orientation interpolation is left
to the IK seed continuity. For curved paths use :mod:`planning.motion_patterns`.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Optional, Tuple

import numpy as np

from config import CONFIG, TrajectoryConfig
from planning.interpolators import cubic, quintic, trapezoidal


_PROFILES: dict = {"quintic": quintic, "cubic": cubic}


def _profile_fn(cfg: TrajectoryConfig) -> Callable[[float, float], Tuple[float, float, float]]:
    if cfg.profile == "trapezoidal":
        return lambda t, T: trapezoidal(t, T, cfg.accel_fraction)
    return _PROFILES.get(cfg.profile, quintic)


@dataclass
class Trajectory:
    """A sampled trajectory: time and per-sample position/velocity/acceleration."""

    t: np.ndarray
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray

    def __len__(self) -> int:
        return len(self.t)

    @property
    def duration(self) -> float:
        return float(self.t[-1]) if len(self.t) else 0.0


class JointTrajectory:
    """Generate a straight-line-in-joint-space point-to-point trajectory."""

    def __init__(self, cfg: Optional[TrajectoryConfig] = None) -> None:
        self.cfg = cfg or CONFIG.trajectory

    def generate(self, q_start, q_goal, duration: Optional[float] = None,
                 dt: Optional[float] = None) -> Trajectory:
        q0 = np.asarray(q_start, dtype=float)
        q1 = np.asarray(q_goal, dtype=float)
        T = float(duration or self.cfg.default_duration_s)
        dt = float(dt or self.cfg.sample_dt)
        profile = _profile_fn(self.cfg)
        n = max(2, int(round(T / dt)) + 1)
        ts = np.linspace(0.0, T, n)
        dq = q1 - q0
        q = np.zeros((n, q0.size))
        qd = np.zeros_like(q)
        qdd = np.zeros_like(q)
        for i, t in enumerate(ts):
            s, sd, sdd = profile(t, T)
            q[i] = q0 + s * dq
            qd[i] = sd * dq
            qdd[i] = sdd * dq
        return Trajectory(t=ts, q=q, qd=qd, qdd=qdd)


class CartesianTrajectory(JointTrajectory):
    """Straight-line-in-Cartesian-space trajectory (position only).

    Identical maths to :class:`JointTrajectory` but named for clarity when the
    interpolated quantity is a 3-D position rather than a joint vector.
    """
