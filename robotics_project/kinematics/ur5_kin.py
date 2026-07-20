"""UR5 kinematics facade (Robot A).

Purpose
-------
Bundle the UR5 model with a preconfigured (non-redundant) DLS IK solver so callers
get one object exposing ``fk``, ``jacobian`` and ``ik`` for Robot A.
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from kinematics.fk import DHRobot
from kinematics.ik import DLSInverseKinematics, IKResult
from kinematics.jacobian import geometric_jacobian
from models.robot_models import build_ur5


class UR5Kinematics:
    """Forward/inverse kinematics for the 6-DOF UR5."""

    def __init__(self) -> None:
        self.robot: DHRobot = build_ur5()
        self._ik = DLSInverseKinematics(self.robot, use_nullspace=False)

    def fk(self, q: Sequence[float]) -> np.ndarray:
        return self.robot.fk(q)

    def jacobian(self, q: Sequence[float]) -> np.ndarray:
        return geometric_jacobian(self.robot, q)

    def ik(self, T_target: np.ndarray,
           q_seed: Optional[Sequence[float]] = None) -> IKResult:
        return self._ik.solve(T_target, q_seed)
