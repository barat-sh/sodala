"""Franka Panda kinematics facade (Robot B) with redundancy resolution.

Purpose
-------
Bundle the 7-DOF Panda model with a DLS IK solver that uses the arm's 1-DOF null
space for joint-limit avoidance. Also exposes a resolved-rate step that maps a
desired end-effector spatial velocity to joint velocities -- this is the interface
the IBVS controller uses (it produces a camera/EE velocity, not a pose).

Redundancy
----------
Because the Panda has 7 joints for a 6-DOF task, ``J`` has a non-trivial null space.
The secondary objective (push joints toward their range centre) is projected into
that null space so it never disturbs the primary Cartesian task.
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from config import CONFIG
from kinematics.dls import (damped_least_squares, joint_limit_gradient,
                            nullspace_projector)
from kinematics.fk import DHRobot
from kinematics.ik import DLSInverseKinematics, IKResult
from kinematics.jacobian import geometric_jacobian, manipulability
from models.robot_models import build_panda


class PandaKinematics:
    """Forward/inverse/velocity kinematics for the 7-DOF Panda."""

    def __init__(self) -> None:
        self.robot: DHRobot = build_panda()
        self._ik = DLSInverseKinematics(self.robot, use_nullspace=True)
        self.cfg = CONFIG.control

    def fk(self, q: Sequence[float]) -> np.ndarray:
        return self.robot.fk(q)

    def jacobian(self, q: Sequence[float]) -> np.ndarray:
        return geometric_jacobian(self.robot, q)

    def manipulability(self, q: Sequence[float]) -> float:
        return manipulability(self.jacobian(q))

    def ik(self, T_target: np.ndarray,
           q_seed: Optional[Sequence[float]] = None) -> IKResult:
        return self._ik.solve(T_target, q_seed)

    def resolved_rate(self, q: Sequence[float],
                      ee_velocity: Sequence[float]) -> np.ndarray:
        """Map a desired 6-vector end-effector velocity to joint velocities.

        ``dq = J^# v + (I - J^# J) q0_dot`` -- DLS primary task plus null-space
        joint-limit avoidance. This is the core of Robot B's velocity controller.
        """
        q = np.asarray(q, dtype=float)
        v = np.asarray(ee_velocity, dtype=float)
        J = self.jacobian(q)
        Jinv = damped_least_squares(J, self.cfg.dls_damping)
        dq = Jinv @ v
        q0_dot = joint_limit_gradient(q, self.robot.joint_lower,
                                      self.robot.joint_upper)
        dq += self.cfg.nullspace_gain * (nullspace_projector(J) @ q0_dot)
        return dq
