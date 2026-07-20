"""Forward kinematics via Denavit-Hartenberg parameters.

Purpose
-------
Provide a generic serial-manipulator forward-kinematics engine used by both the
UR5 (standard DH) and the Franka Panda (modified DH). The same :class:`DHRobot`
object is reused by the Jacobian and IK modules, so FK is defined exactly once.

Algorithm
---------
Each link contributes a homogeneous transform built from its DH row. For standard
(Denavit-Hartenberg) convention::

    A_i = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i)

For modified (Craig) convention::

    A_i = Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i)

The end-effector pose is the product ``T = A_1 A_2 ... A_n T_tool``.

Complexity
----------
O(n) 4x4 matrix multiplications for n joints.

Limitations
-----------
Only revolute joints are modelled (all joints here are revolute). Prismatic joints
would require adding ``d`` as the joint variable; not needed for UR5/Panda.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np


@dataclass
class DHLink:
    """One Denavit-Hartenberg link row.

    Attributes
    ----------
    a, alpha, d :
        Constant DH parameters (theta is the joint variable, added at FK time).
    theta_offset :
        Constant offset added to the joint variable (models a non-zero home angle).
    """

    a: float
    alpha: float
    d: float
    theta_offset: float = 0.0


class DHRobot:
    """Serial revolute manipulator defined by a list of :class:`DHLink` rows."""

    def __init__(self, links: Sequence[DHLink], convention: str = "standard",
                 tool: Optional[np.ndarray] = None, name: str = "robot",
                 joint_lower: Optional[Sequence[float]] = None,
                 joint_upper: Optional[Sequence[float]] = None) -> None:
        if convention not in ("standard", "modified"):
            raise ValueError("convention must be 'standard' or 'modified'")
        self.links = list(links)
        self.convention = convention
        self.name = name
        self.tool = np.eye(4) if tool is None else np.asarray(tool, dtype=float)
        self.n = len(self.links)
        self.joint_lower = (np.full(self.n, -np.pi) if joint_lower is None
                            else np.asarray(joint_lower, dtype=float))
        self.joint_upper = (np.full(self.n, np.pi) if joint_upper is None
                            else np.asarray(joint_upper, dtype=float))

    # ------------------------------------------------------------------ #
    def _link_transform(self, link: DHLink, theta: float) -> np.ndarray:
        """Homogeneous transform for a single link given its joint angle."""
        th = theta + link.theta_offset
        ct, st = np.cos(th), np.sin(th)
        ca, sa = np.cos(link.alpha), np.sin(link.alpha)
        if self.convention == "standard":
            return np.array([
                [ct, -st * ca, st * sa, link.a * ct],
                [st, ct * ca, -ct * sa, link.a * st],
                [0.0, sa, ca, link.d],
                [0.0, 0.0, 0.0, 1.0],
            ])
        # modified (Craig)
        return np.array([
            [ct, -st, 0.0, link.a],
            [st * ca, ct * ca, -sa, -sa * link.d],
            [st * sa, ct * sa, ca, ca * link.d],
            [0.0, 0.0, 0.0, 1.0],
        ])

    # ------------------------------------------------------------------ #
    def link_transforms(self, q: Sequence[float]) -> List[np.ndarray]:
        """Return the cumulative base->link_i transforms for i = 0..n (n+1 frames).

        Frame 0 is the base (identity). Frame n is the flange (before tool).
        The tool transform is *not* appended here (see :meth:`fk`).
        """
        q = np.asarray(q, dtype=float)
        if q.shape[0] != self.n:
            raise ValueError(f"{self.name}: expected {self.n} joints, got {q.shape[0]}")
        frames = [np.eye(4)]
        T = np.eye(4)
        for i, link in enumerate(self.links):
            T = T @ self._link_transform(link, q[i])
            frames.append(T.copy())
        return frames

    def fk(self, q: Sequence[float]) -> np.ndarray:
        """Return the 4x4 end-effector pose (including the tool transform)."""
        frames = self.link_transforms(q)
        return frames[-1] @ self.tool

    def ee_position(self, q: Sequence[float]) -> np.ndarray:
        """Convenience: Cartesian position of the end-effector."""
        return self.fk(q)[:3, 3]

    def clamp(self, q: Sequence[float]) -> np.ndarray:
        """Clamp a configuration to the joint limits."""
        return np.clip(np.asarray(q, dtype=float), self.joint_lower, self.joint_upper)

    def within_limits(self, q: Sequence[float], tol: float = 1e-9) -> bool:
        q = np.asarray(q, dtype=float)
        return bool(np.all(q >= self.joint_lower - tol)
                    and np.all(q <= self.joint_upper + tol))
