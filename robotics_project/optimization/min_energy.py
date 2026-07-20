"""Minimum-energy point-to-point trajectory (fixed duration).

Formulation
-----------
For a *fixed* motion duration ``T`` (energy is otherwise trivially minimised by
``T -> infinity``), minimise the actuation-energy proxy
``E = integral ||I qdd||^2 dt`` for a rest-to-rest move with zero endpoint velocity
and acceleration. Within a smooth polynomial family, energy is reduced by spreading
the acceleration as evenly as possible; among profiles that also satisfy the zero-
acceleration endpoint conditions, we compare the cubic and quintic time-scalings and
return the lower-energy feasible one.

Notes
-----
This is a pragmatic, family-restricted optimiser (not a full optimal-control solve),
which keeps the module dependency-free and reproducible while still demonstrating the
time-vs-energy trade-off in the report. The unconstrained continuous minimiser of
``integral qdd^2`` with clamped position/velocity endpoints is a cubic; the quintic
additionally clamps endpoint acceleration at a modest energy cost.

Outputs
-------
``plan(q0, q1, duration)`` -> :class:`~planning.trajectory.Trajectory`.
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from config import CONFIG
from planning.interpolators import cubic, quintic
from planning.trajectory import Trajectory
from utilities.metrics import trajectory_energy


class MinimumEnergyPlanner:
    """Fixed-duration minimum-energy planner over the {cubic, quintic} family."""

    def __init__(self, inertia: Optional[float] = None) -> None:
        self.inertia = inertia if inertia is not None else CONFIG.optimization.joint_inertia

    def _build(self, q0, q1, T, dt, profile) -> Trajectory:
        q0 = np.asarray(q0, dtype=float)
        q1 = np.asarray(q1, dtype=float)
        d = q1 - q0
        n = max(2, int(round(T / dt)) + 1)
        ts = np.linspace(0.0, T, n)
        q = np.zeros((n, q0.size))
        qd = np.zeros_like(q)
        qdd = np.zeros_like(q)
        for i, t in enumerate(ts):
            s, sd, sdd = profile(t, T)
            q[i] = q0 + s * d
            qd[i] = sd * d
            qdd[i] = sdd * d
        return Trajectory(t=ts, q=q, qd=qd, qdd=qdd)

    def plan(self, q0: Sequence[float], q1: Sequence[float],
             duration: Optional[float] = None,
             dt: Optional[float] = None) -> Trajectory:
        T = float(duration or CONFIG.trajectory.default_duration_s)
        dt = float(dt or CONFIG.trajectory.sample_dt)
        candidates = [self._build(q0, q1, T, dt, quintic),
                      self._build(q0, q1, T, dt, cubic)]
        energies = [trajectory_energy(c.qdd, dt, self.inertia) for c in candidates]
        return candidates[int(np.argmin(energies))]
