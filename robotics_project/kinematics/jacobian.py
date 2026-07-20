"""Geometric Jacobian and manipulability.

Purpose
-------
Compute the 6xn geometric (basic) Jacobian mapping joint velocities to the
end-effector spatial velocity ``[v; omega]`` expressed in the base frame, plus a
manipulability measure used for singularity monitoring and as a null-space
secondary objective.

Algorithm
---------
For a serial chain of revolute joints, column ``i`` of the Jacobian is::

    J_i = [ z_{i-1} x (p_e - p_{i-1}) ; z_{i-1} ]

where ``z_{i-1}`` is the i-th joint axis and ``p_{i-1}`` its origin, both read
from the cumulative FK frames, and ``p_e`` is the end-effector position.

Complexity
----------
O(n) given the FK frames (which are themselves O(n)).
"""

from __future__ import annotations

from typing import Sequence

import numpy as np

from kinematics.fk import DHRobot


def geometric_jacobian(robot: DHRobot, q: Sequence[float]) -> np.ndarray:
    """Return the 6xn geometric Jacobian in the base frame (all-revolute chain).

    The axis of joint ``i`` is the z-axis of a different frame depending on the DH
    convention: for *standard* DH it is ``z_{i-1}`` (frame before the link), while
    for *modified* (Craig) DH the joint rotation is about ``z_i`` (the frame the
    link transform lands on). ``frames`` holds base->frame transforms with
    ``frames[0]`` the base, so we index ``frames[i]`` (standard) or ``frames[i+1]``
    (modified).
    """
    frames = robot.link_transforms(q)
    T_ee = frames[-1] @ robot.tool
    p_e = T_ee[:3, 3]
    axis_offset = 1 if robot.convention == "modified" else 0
    J = np.zeros((6, robot.n))
    for i in range(robot.n):
        T_axis = frames[i + axis_offset]   # frame whose z-axis is joint i's axis
        z = T_axis[:3, 2]                  # joint rotation axis
        p = T_axis[:3, 3]                  # a point on that axis
        J[:3, i] = np.cross(z, p_e - p)    # linear velocity contribution
        J[3:, i] = z                       # angular velocity contribution
    return J


def numerical_jacobian(robot: DHRobot, q: Sequence[float],
                       eps: float = 1e-6) -> np.ndarray:
    """Finite-difference Jacobian (position + axis-angle). Used to validate the
    analytic geometric Jacobian in the test-suite."""
    from utilities.transforms import matrix_to_axis_angle

    q = np.asarray(q, dtype=float)
    T0 = robot.fk(q)
    J = np.zeros((6, robot.n))
    for i in range(robot.n):
        dq = q.copy()
        dq[i] += eps
        T1 = robot.fk(dq)
        J[:3, i] = (T1[:3, 3] - T0[:3, 3]) / eps
        dR = T0[:3, :3].T @ T1[:3, :3]
        J[3:, i] = (T0[:3, :3] @ matrix_to_axis_angle(dR)) / eps
    return J


def manipulability(J: np.ndarray) -> float:
    """Yoshikawa manipulability index ``sqrt(det(J J^T))`` (0 at a singularity)."""
    JJt = J @ J.T
    det = np.linalg.det(JJt)
    return float(np.sqrt(max(det, 0.0)))
