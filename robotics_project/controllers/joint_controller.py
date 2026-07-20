"""Joint-space command helpers with limit/velocity saturation.

Purpose
-------
Thin controllers that push joint targets (position or velocity) to a robot through
the sim bridge while enforcing joint-position limits and velocity saturation. Keeps
the actuation policy (clamping, saturation) in one place, separate from the
higher-level state machines.

Two controllers
---------------
- :class:`PositionJointController` -- streams position setpoints from a planned
  trajectory (Robot A).
- :class:`VelocityJointController` -- streams saturated joint-velocity commands
  (Robot B's visual servo).
"""

from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from utilities.logger import get_logger

_log = get_logger("JointController")


class PositionJointController:
    """Send position setpoints to a robot's joints (with limit clamping)."""

    def __init__(self, bridge, joint_handles: Sequence[int],
                 q_lower: np.ndarray, q_upper: np.ndarray) -> None:
        self.bridge = bridge
        self.joints = list(joint_handles)
        self.q_lower = np.asarray(q_lower, dtype=float)
        self.q_upper = np.asarray(q_upper, dtype=float)

    def command(self, q: Sequence[float]) -> np.ndarray:
        q_clamped = np.clip(np.asarray(q, dtype=float), self.q_lower, self.q_upper)
        self.bridge.set_joint_target_positions(self.joints, q_clamped)
        return q_clamped


class VelocityJointController:
    """Send saturated joint-velocity commands (with soft limit avoidance).

    Velocities are scaled down uniformly if any joint exceeds its saturation limit
    (preserving direction), and are zeroed on joints that would drive past a limit.

    ``send_fn`` decouples the controller from the bridge API: Robot B passes its
    :class:`~utilities.sim_bridge.VisionOnlyBridge.set_joint_target_velocities`
    (which takes only values, enforcing the vision-only contract), so the controller
    never gains access to arbitrary joint handles.
    """

    def __init__(self, send_fn, v_max: np.ndarray, q_lower: np.ndarray,
                 q_upper: np.ndarray, saturation_frac: float = 0.5) -> None:
        self._send = send_fn
        self.v_max = np.asarray(v_max, dtype=float) * saturation_frac
        self.q_lower = np.asarray(q_lower, dtype=float)
        self.q_upper = np.asarray(q_upper, dtype=float)

    def saturate(self, dq: np.ndarray, q_current: np.ndarray,
                 margin: float = 0.05) -> np.ndarray:
        """Uniformly scale ``dq`` to respect velocity limits and stop at joint limits."""
        dq = np.nan_to_num(np.asarray(dq, dtype=float).copy(), nan=0.0,
                           posinf=0.0, neginf=0.0)
        # Uniform down-scaling preserves the commanded direction.
        ratio = np.max(np.abs(dq) / self.v_max) if np.any(self.v_max > 0) else 0.0
        if ratio > 1.0:
            dq /= ratio
        # Zero out components pushing a joint past its (margined) limit.
        for i in range(len(dq)):
            if q_current[i] >= self.q_upper[i] - margin and dq[i] > 0:
                dq[i] = 0.0
            elif q_current[i] <= self.q_lower[i] + margin and dq[i] < 0:
                dq[i] = 0.0
        return dq

    def command(self, dq: Sequence[float], q_current: Sequence[float]) -> np.ndarray:
        dq_safe = self.saturate(np.asarray(dq, dtype=float),
                                np.asarray(q_current, dtype=float))
        self._send(dq_safe)
        return dq_safe
