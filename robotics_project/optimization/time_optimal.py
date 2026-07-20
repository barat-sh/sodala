"""Time-optimal point-to-point trajectory under velocity/acceleration limits.

Formulation
-----------
Minimise the total motion time ``T`` for a rest-to-rest joint move from ``q0`` to
``q1`` subject to per-joint velocity and acceleration bounds, restricted to the
family of *synchronised trapezoidal-velocity* profiles (bang-coast-bang). All joints
share one normalised time-scaling ``s(t) in [0,1]`` (so they start, cruise and stop
together -- coordinated motion), parameterised by the acceleration fraction ``af``.

Rationale
---------
For a single joint, rest-to-rest, with bounded velocity and acceleration, the
minimum-time solution is exactly the trapezoidal (or triangular) profile -- this is a
classical result (bang-bang in acceleration). Sharing one time-scaling keeps the arm
on the straight joint-space path while remaining time-optimal within this family.

Solution approach
-----------------
For a fixed ``af`` the minimum feasible duration has a closed form::

    T_vel_i = |d_i| / ((1-af) v_max_i)
    T_acc_i = sqrt(|d_i| / (af (1-af) a_max_i))
    T(af)   = max_i max(T_vel_i, T_acc_i)

We then grid-search ``af in (0, 0.5]`` and keep the ``af`` giving the smallest
``T(af)``. Because velocity scales as 1/T and acceleration as 1/T^2, every joint is
feasible at the resulting ``T``.

Outputs
-------
``plan(q0, q1)`` -> (:class:`~planning.trajectory.Trajectory`, ``min_time``).
"""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

import numpy as np

from config import CONFIG, OptimizationConfig
from planning.interpolators import trapezoidal
from planning.trajectory import Trajectory


class TimeOptimalPlanner:
    """Synchronised trapezoidal time-optimal planner."""

    def __init__(self, v_max: Sequence[float], a_max: Sequence[float],
                 cfg: Optional[OptimizationConfig] = None) -> None:
        self.cfg = cfg or CONFIG.optimization
        self.v_max = np.asarray(v_max, dtype=float) * self.cfg.velocity_limit_frac
        self.a_max = np.asarray(a_max, dtype=float) * self.cfg.acceleration_limit_frac

    # ------------------------------------------------------------------ #
    def _min_time_for_af(self, d: np.ndarray, af: float) -> float:
        """Closed-form minimum duration for a given acceleration fraction."""
        ad = np.abs(d)
        with np.errstate(divide="ignore", invalid="ignore"):
            t_vel = ad / ((1.0 - af) * self.v_max)
            t_acc = np.sqrt(ad / (af * (1.0 - af) * self.a_max))
        t_vel = np.nan_to_num(t_vel, nan=0.0, posinf=0.0)
        t_acc = np.nan_to_num(t_acc, nan=0.0, posinf=0.0)
        return float(max(np.max(t_vel), np.max(t_acc)))

    def optimal_time(self, q0: Sequence[float], q1: Sequence[float]
                     ) -> Tuple[float, float]:
        """Return ``(T_min, af_best)`` over a grid of acceleration fractions."""
        d = np.asarray(q1, dtype=float) - np.asarray(q0, dtype=float)
        if np.allclose(d, 0.0):
            return 0.0, 0.25
        afs = np.linspace(0.05, 0.5, 46)
        times = np.array([self._min_time_for_af(d, af) for af in afs])
        idx = int(np.argmin(times))
        return float(times[idx]), float(afs[idx])

    def plan(self, q0: Sequence[float], q1: Sequence[float],
             dt: Optional[float] = None) -> Tuple[Trajectory, float]:
        """Generate the time-optimal synchronised trajectory."""
        q0 = np.asarray(q0, dtype=float)
        q1 = np.asarray(q1, dtype=float)
        d = q1 - q0
        T, af = self.optimal_time(q0, q1)
        dt = float(dt or CONFIG.trajectory.sample_dt)
        n = max(2, int(round(T / dt)) + 1)
        ts = np.linspace(0.0, T, n)
        q = np.zeros((n, q0.size))
        qd = np.zeros_like(q)
        qdd = np.zeros_like(q)
        for i, t in enumerate(ts):
            s, sd, sdd = trapezoidal(t, T, af)
            q[i] = q0 + s * d
            qd[i] = sd * d
            qdd[i] = sdd * d
        return Trajectory(t=ts, q=q, qd=qd, qdd=qdd), T
