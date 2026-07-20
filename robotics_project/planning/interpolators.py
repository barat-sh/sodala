"""Scalar time-scaling profiles for trajectory generation.

Purpose
-------
Provide the 1-D time-scaling functions ``s(t) in [0, 1]`` (and their derivatives)
that a trajectory maps onto a Cartesian or joint-space path. Three profiles are
implemented:

- **Quintic** (5th-order polynomial): zero velocity *and* acceleration at both
  endpoints -> C2-continuous, smooth start/stop. Default.
- **Trapezoidal velocity**: constant-acceleration / constant-velocity / constant-
  deceleration; time-optimal for a bounded-velocity, bounded-acceleration point-to-
  point move (bang-coast-bang), hence the building block for the time-optimal planner.
- **Cubic** (3rd-order): zero velocity at endpoints (acceleration is discontinuous).

Each function returns ``(s, sd, sdd)`` = position, velocity, acceleration of the
normalised path parameter at time ``t`` over total duration ``T``.

Mathematics
-----------
Quintic: ``s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5`` with ``tau = t/T``.
"""

from __future__ import annotations

from typing import Tuple

import numpy as np


def quintic(t: float, T: float) -> Tuple[float, float, float]:
    """Quintic time-scaling ``s, sd, sdd`` at time ``t`` for duration ``T``."""
    if T <= 0:
        return 1.0, 0.0, 0.0
    t = float(np.clip(t, 0.0, T))
    tau = t / T
    s = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
    sd = (30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4) / T
    sdd = (60 * tau - 180 * tau ** 2 + 120 * tau ** 3) / (T ** 2)
    return s, sd, sdd


def cubic(t: float, T: float) -> Tuple[float, float, float]:
    """Cubic time-scaling ``s, sd, sdd`` (zero endpoint velocity)."""
    if T <= 0:
        return 1.0, 0.0, 0.0
    t = float(np.clip(t, 0.0, T))
    tau = t / T
    s = 3 * tau ** 2 - 2 * tau ** 3
    sd = (6 * tau - 6 * tau ** 2) / T
    sdd = (6 - 12 * tau) / (T ** 2)
    return s, sd, sdd


def trapezoidal(t: float, T: float, accel_fraction: float = 0.25
                ) -> Tuple[float, float, float]:
    """Trapezoidal-velocity time-scaling ``s, sd, sdd``.

    ``accel_fraction`` in (0, 0.5] is the fraction of ``T`` spent accelerating
    (and, symmetrically, decelerating). The cruise velocity is chosen so the
    integral of the profile is exactly 1 (i.e. ``s`` travels 0 -> 1).
    """
    if T <= 0:
        return 1.0, 0.0, 0.0
    t = float(np.clip(t, 0.0, T))
    tau = t / T
    af = float(np.clip(accel_fraction, 1e-3, 0.5))
    # Peak (cruise) velocity in normalised units so total displacement == 1.
    v = 1.0 / (1.0 - af)
    a = v / af
    if tau < af:                              # acceleration phase
        s = 0.5 * a * tau ** 2
        sd = a * tau
        sdd = a
    elif tau <= 1.0 - af:                     # cruise phase
        s = 0.5 * a * af ** 2 + v * (tau - af)
        sd = v
        sdd = 0.0
    else:                                     # deceleration phase
        td = 1.0 - tau
        s = 1.0 - 0.5 * a * td ** 2
        sd = a * td
        sdd = -a
    # Convert derivatives from d/dtau to d/dt.
    return s, sd / T, sdd / (T ** 2)
