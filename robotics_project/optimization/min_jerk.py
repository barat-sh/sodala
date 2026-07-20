"""Minimum-jerk point-to-point trajectory.

Formulation
-----------
Minimise the integral of squared jerk ``J = integral ||d^3 q / dt^3||^2 dt`` for a
rest-to-rest move over a *fixed* duration ``T`` with zero endpoint velocity and
acceleration. The calculus-of-variations solution is the well-known 5th-order
(quintic) polynomial time-scaling ``s(t) = 10 tau^3 - 15 tau^4 + 6 tau^5``.

Why it matters
--------------
Minimum-jerk profiles are smooth (C2), reduce vibration and actuator wear, and are a
classic model of biological point-to-point motion. Here they serve as the "smooth but
not time-optimal" baseline against which the time-optimal profile is compared.

Outputs
-------
``plan(q0, q1, duration)`` -> :class:`~planning.trajectory.Trajectory`.
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from config import CONFIG
from planning.interpolators import quintic
from planning.trajectory import Trajectory


class MinimumJerkPlanner:
    """Quintic (minimum-jerk) point-to-point planner."""

    def plan(self, q0: Sequence[float], q1: Sequence[float],
             duration: Optional[float] = None,
             dt: Optional[float] = None) -> Trajectory:
        q0 = np.asarray(q0, dtype=float)
        q1 = np.asarray(q1, dtype=float)
        d = q1 - q0
        T = float(duration or CONFIG.trajectory.default_duration_s)
        dt = float(dt or CONFIG.trajectory.sample_dt)
        n = max(2, int(round(T / dt)) + 1)
        ts = np.linspace(0.0, T, n)
        q = np.zeros((n, q0.size))
        qd = np.zeros_like(q)
        qdd = np.zeros_like(q)
        for i, t in enumerate(ts):
            s, sd, sdd = quintic(t, T)
            q[i] = q0 + s * d
            qd[i] = sd * d
            qdd[i] = sdd * d
        return Trajectory(t=ts, q=q, qd=qd, qdd=qdd)
