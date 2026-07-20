"""Iterative inverse kinematics (damped least squares + null-space).

Purpose
-------
A single IK solver that serves both robots:

- **UR5** (6 DOF, non-redundant): resolves a full 6-DOF pose target.
- **Panda** (7 DOF, redundant): resolves the same 6-DOF pose while using the
  1-DOF null space to keep joints away from their limits (redundancy resolution).

Algorithm
---------
Resolved-rate iteration::

    e   = pose_error(fk(q), T_target)             # 6-vector [dp; d-omega]
    dq  = J^# e + alpha (I - J^# J) q0_dot         # DLS + null-space secondary task
    q  <- clamp(q + dq)                            # step & respect joint limits

repeated until ``||e|| < tol`` or ``max_iters``. ``J^#`` is the damped-least-squares
inverse, giving robustness near singularities.

Inputs / Outputs
----------------
``solve(T_target, q_seed)`` -> ``IKResult(q, success, iterations, error_norm)``.

Limitations
-----------
Local method: convergence depends on the seed. For repetitive motion we always seed
with the previous solution, which keeps the arm on a continuous branch and avoids
configuration flips.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

from config import CONFIG, ControlConfig
from kinematics.dls import (damped_least_squares, joint_limit_gradient,
                            nullspace_projector)
from kinematics.fk import DHRobot
from kinematics.jacobian import geometric_jacobian, manipulability
from utilities.exceptions import IKError
from utilities.transforms import pose_error


@dataclass
class IKResult:
    q: np.ndarray
    success: bool
    iterations: int
    error_norm: float
    manipulability: float


class DLSInverseKinematics:
    """Damped-least-squares IK with optional null-space redundancy resolution."""

    def __init__(self, robot: DHRobot, cfg: Optional[ControlConfig] = None,
                 use_nullspace: bool = False, max_iters: int = 200,
                 tol: float = 1e-4, step_scale: float = 1.0,
                 damping: float = 0.02, max_joint_step: float = 0.2,
                 restarts: int = 12, seed: int = 0) -> None:
        self.robot = robot
        self.cfg = cfg or CONFIG.control
        self.use_nullspace = use_nullspace
        self.max_iters = max_iters
        self.tol = tol
        self.step_scale = step_scale
        # IK uses its own (small) damping for accurate convergence; the control
        # loop keeps the larger ``ControlConfig.dls_damping`` for robustness.
        self.damping = damping
        # Per-iteration ||dq|| cap; prevents overshoot for large initial errors.
        self.max_joint_step = max_joint_step
        # Random-restart budget when the seeded solve gets stuck in a local basin.
        self.restarts = restarts
        self._rng = np.random.default_rng(seed)

    def solve(self, T_target: np.ndarray,
              q_seed: Optional[Sequence[float]] = None) -> IKResult:
        """Solve IK for a 4x4 pose target.

        First attempts the seeded solve (which preserves branch continuity for
        streaming motion); if that fails, retries from random within-limit seeds so
        an unlucky initial basin does not report a reachable target as unreachable.
        """
        q0 = (self.robot.clamp(q_seed) if q_seed is not None
              else np.zeros(self.robot.n))
        best = self._descend(T_target, q0)
        if best.success:
            return best
        for _ in range(self.restarts):
            rand_seed = self._rng.uniform(self.robot.joint_lower,
                                          self.robot.joint_upper)
            res = self._descend(T_target, rand_seed)
            if res.error_norm < best.error_norm:
                best = res
            if best.success:
                break
        return best

    def _descend(self, T_target: np.ndarray, q_init: np.ndarray) -> IKResult:
        """Run the damped-least-squares descent from a single seed."""
        q = self.robot.clamp(q_init)
        err_norm = np.inf
        it = 0
        for it in range(1, self.max_iters + 1):
            T = self.robot.fk(q)
            e = pose_error(T, T_target)
            err_norm = float(np.linalg.norm(e))
            if err_norm < self.tol:
                break
            J = geometric_jacobian(self.robot, q)
            Jinv = damped_least_squares(J, self.damping)
            dq = Jinv @ e
            if self.use_nullspace and self.robot.n > 6:
                q0_dot = joint_limit_gradient(q, self.robot.joint_lower,
                                              self.robot.joint_upper)
                # Fade the secondary task as the primary error shrinks so it never
                # prevents tight convergence of the end-effector pose.
                fade = min(1.0, err_norm)
                dq += (self.cfg.nullspace_gain * fade
                       * (nullspace_projector(J) @ q0_dot))
            dq *= self.step_scale
            step_norm = np.linalg.norm(dq)
            if step_norm > self.max_joint_step:
                dq *= self.max_joint_step / step_norm
            q = self.robot.clamp(q + dq)
        w = manipulability(geometric_jacobian(self.robot, q))
        return IKResult(q=q, success=err_norm < self.tol, iterations=it,
                        error_norm=err_norm, manipulability=w)

    def solve_or_raise(self, T_target: np.ndarray,
                       q_seed: Optional[Sequence[float]] = None) -> np.ndarray:
        res = self.solve(T_target, q_seed)
        if not res.success:
            raise IKError(f"{self.robot.name}: IK failed to converge "
                          f"(||e||={res.error_norm:.4g} after {res.iterations} iters)")
        return res.q
