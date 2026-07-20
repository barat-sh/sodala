"""Linear-algebra helpers for redundancy-aware inverse kinematics.

Purpose
-------
Provide the numerical building blocks shared by the IK solvers:

- Moore-Penrose pseudo-inverse (via SVD).
- Damped least squares (Levenberg-Marquardt) inverse, which stays well-conditioned
  near singularities at the cost of a small tracking bias.
- Null-space projector for redundant manipulators (the Panda), enabling a secondary
  task (joint-limit / manipulability optimisation) without disturbing the primary
  end-effector task.

Mathematics
-----------
Pseudo-inverse:      ``J^+ = J^T (J J^T)^{-1}`` (full row rank).
Damped LS:           ``J^# = J^T (J J^T + lambda^2 I)^{-1}``.
Redundancy control:  ``dq = J^# e + (I - J^# J) q0_dot`` where ``q0_dot`` is the
                      gradient of a secondary objective; the second term lies in the
                      null space of J and does not affect the task velocity.
"""

from __future__ import annotations

import numpy as np


def pseudo_inverse(J: np.ndarray, rcond: float = 1e-8) -> np.ndarray:
    """Moore-Penrose pseudo-inverse via numpy's SVD-based routine."""
    return np.linalg.pinv(J, rcond=rcond)


def damped_least_squares(J: np.ndarray, damping: float) -> np.ndarray:
    """Damped-least-squares (right) inverse ``J^T (J J^T + lambda^2 I)^{-1}``.

    Works for redundant (rows < cols) and non-redundant Jacobians. ``damping`` is
    the Levenberg-Marquardt factor lambda; larger => more stable near singularities,
    less accurate.
    """
    J = np.asarray(J, dtype=float)
    m = J.shape[0]
    return J.T @ np.linalg.inv(J @ J.T + (damping ** 2) * np.eye(m))


def nullspace_projector(J: np.ndarray, rcond: float = 1e-8) -> np.ndarray:
    """Return the orthogonal null-space projector ``I - J^+ J`` of ``J``.

    Uses the Moore-Penrose pseudo-inverse (not the damped inverse) so that the
    projector is exact: ``J (I - J^+ J) = 0`` to machine precision. This keeps the
    secondary (null-space) task from leaking into the primary Cartesian task.
    """
    n = J.shape[1]
    Jpinv = np.linalg.pinv(J, rcond=rcond)
    return np.eye(n) - Jpinv @ J


def joint_limit_gradient(q: np.ndarray, q_lower: np.ndarray,
                         q_upper: np.ndarray) -> np.ndarray:
    """Gradient (to be *descended*) of a joint-limit-avoidance cost.

    Uses the classic distance-from-midpoint objective
    ``H(q) = (1/2n) sum ((q_i - q_mid_i)/(q_up_i - q_low_i))^2``.
    Returning ``-dH/dq`` gives a velocity that pushes joints toward their range
    centre, keeping the redundant arm away from its limits.
    """
    q = np.asarray(q, dtype=float)
    q_mid = 0.5 * (q_upper + q_lower)
    q_range = (q_upper - q_lower)
    grad = (q - q_mid) / (q_range ** 2)
    return -grad / len(q)
