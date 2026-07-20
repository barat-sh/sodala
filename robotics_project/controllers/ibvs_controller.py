"""Image-Based Visual Servoing (IBVS) controller.

Purpose
-------
Compute a camera-frame velocity that drives the observed image features toward their
desired values, using the classical interaction (image Jacobian) matrix. This is the
heart of Robot B's vision-only synchronization: it never sees Robot A's state, only
image features.

Feature vector
--------------
``s = [x, y, a]`` where ``(x, y)`` are the normalised centroid coordinates and ``a``
is an apparent-size feature (proxy for standoff/depth). The error is ``e = s - s*``.

Interaction matrix
------------------
For a normalised image point ``(x, y)`` at depth ``Z``, the point-feature interaction
matrix (relating feature velocity to the 6-DOF camera twist ``[v; omega]``) is::

    L_p = [[-1/Z,    0,   x/Z,    x y,   -(1+x^2),  y ],
           [   0, -1/Z,   y/Z,  1+y^2,     -x y,   -x ]]

The apparent-size feature responds chiefly to motion along the optical axis; to first
order ``a_dot ~ (a/Z) v_z``, giving the row ``L_a = [0, 0, a/Z, 0, 0, 0]``.

Control law
-----------
``v_c = -lambda * L^+ e`` where ``L^+`` is the (damped) pseudo-inverse of the stacked
interaction matrix and ``lambda>0`` is the servo gain. With an accurate ``L`` this
yields locally exponential decrease of the image error (``e_dot = -lambda e``),
i.e. a stable, exponentially-convergent closed loop.

Complexity
----------
O(1): a fixed 3x6 pseudo-inverse per control step.

Limitations
-----------
IBVS is only *locally* stable; large rotations about the optical axis can induce
camera retreat. Depth ``Z`` is estimated (ArUco: exact; colour: from apparent size),
and the interaction matrix uses this estimate, which the damping term tolerates.
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from config import CONFIG, ControlConfig
from kinematics.dls import damped_least_squares


class IBVSController:
    """Classical image-based visual servo over the ``[x, y, a]`` feature set."""

    def __init__(self, cfg: Optional[ControlConfig] = None) -> None:
        self.cfg = cfg or CONFIG.control
        self.lam = self.cfg.ibvs_lambda

    # ------------------------------------------------------------------ #
    @staticmethod
    def interaction_matrix(x: float, y: float, a: float, Z: float) -> np.ndarray:
        """Return the 3x6 interaction matrix for features ``[x, y, a]`` at depth Z."""
        Z = max(float(Z), 1e-3)
        L = np.array([
            [-1.0 / Z, 0.0, x / Z, x * y, -(1.0 + x ** 2), y],
            [0.0, -1.0 / Z, y / Z, 1.0 + y ** 2, -x * y, -x],
            [0.0, 0.0, a / Z, 0.0, 0.0, 0.0],
        ])
        return L

    def camera_velocity(self, feature: np.ndarray, feature_error: np.ndarray,
                        depth: float) -> np.ndarray:
        """Return the 6-vector camera twist ``[vx,vy,vz,wx,wy,wz]`` command.

        Parameters
        ----------
        feature : current feature ``[x, y, a]`` (normalised centroid + size term).
        feature_error : ``e = s - s*``.
        depth : estimated object depth ``Z`` (m).
        """
        x, y, a = feature
        L = self.interaction_matrix(x, y, a, depth)
        L_pinv = damped_least_squares(L, self.cfg.dls_damping)
        v_c = -self.lam * (L_pinv @ np.asarray(feature_error, dtype=float))
        return v_c
