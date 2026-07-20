"""Parallel-gripper controller for Robot A.

Purpose
-------
Abstract opening/closing the UR5's parallel gripper and (in simulation) attaching
the object to the end-effector on a successful grasp. Kept minimal and sim-agnostic:
the actual attach uses CoppeliaSim's ``sim.setObjectParent`` if handles are provided,
otherwise the class simply tracks logical open/closed state (useful for tests).
"""

from __future__ import annotations

from typing import Optional

from config import CONFIG, GripperConfig
from utilities.logger import get_logger

_log = get_logger("Gripper")


class Gripper:
    """Logical + simulated parallel gripper."""

    def __init__(self, bridge=None, gripper_handle: Optional[int] = None,
                 object_handle: Optional[int] = None,
                 cfg: Optional[GripperConfig] = None) -> None:
        self.bridge = bridge
        self.gripper_handle = gripper_handle
        self.object_handle = object_handle
        self.cfg = cfg or CONFIG.gripper
        self.is_closed = False

    def open(self) -> None:
        """Open the gripper and detach any held object."""
        self.is_closed = False
        if self.bridge is not None and self.object_handle is not None:
            try:
                self.bridge.sim.setObjectParent(self.object_handle, -1, True)
            except Exception:  # pragma: no cover - sim dependent
                _log.warning("Gripper open: could not detach object")
        _log.info("Gripper opened")

    def close(self) -> None:
        """Close the gripper and attach the object to the end-effector."""
        self.is_closed = True
        if (self.bridge is not None and self.object_handle is not None
                and self.gripper_handle is not None):
            try:
                self.bridge.sim.setObjectParent(self.object_handle,
                                                self.gripper_handle, True)
            except Exception:  # pragma: no cover - sim dependent
                _log.warning("Gripper close: could not attach object")
        _log.info("Gripper closed")
