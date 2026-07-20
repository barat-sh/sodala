"""Wrapper around CoppeliaSim's native inverse-kinematics module (``simIK``).

Purpose
-------
Drive a manipulator to Cartesian pose targets using CoppeliaSim's *own* kinematic
model rather than an offline DH model. This sidesteps any joint zero-offset / axis-
direction differences between the textbook DH parameters and the shipped robot models
(the reason analytic joint commands can send the real arm to the wrong pose).

Usage
-----
    ik = CoppeliaIK(bridge, base_handle, tip_dummy, target_dummy)
    ik.move_to(pose7)      # pose = [x,y,z, qx,qy,qz,qw] in world; solves + applies

The ``tip_dummy`` must be a dummy rigidly attached to the last link; ``target_dummy``
is a free dummy whose pose we command each step. ``simIK`` solves the chain so the tip
reaches the target and writes the joint values back into the scene.

Notes
-----
API names differ slightly across CoppeliaSim versions; both ``handleGroups`` and the
older ``handleGroup`` are attempted. All calls are guarded so a version mismatch raises
a clear :class:`~utilities.exceptions.IKError` instead of an opaque failure.
"""

from __future__ import annotations

from typing import Sequence

from utilities.exceptions import IKError
from utilities.logger import get_logger

_log = get_logger("CoppeliaIK")


class CoppeliaIK:
    """One IK group solving a base→tip chain toward a target dummy."""

    def __init__(self, bridge, base_handle: int, tip_handle: int,
                 target_handle: int, damping: float = 0.1,
                 max_iterations: int = 20) -> None:
        self.bridge = bridge
        self.sim = bridge.sim
        try:
            self.simIK = bridge.client.require("simIK")
        except Exception as exc:  # pragma: no cover
            raise IKError("simIK module unavailable in this CoppeliaSim build") from exc

        self.target = target_handle
        self.tip = tip_handle
        try:
            self.env = self.simIK.createEnvironment()
            self.group = self.simIK.createGroup(self.env)
            self.simIK.setGroupCalculation(
                self.env, self.group,
                self.simIK.method_damped_least_squares, damping, max_iterations)
            self.simIK.addElementFromScene(
                self.env, self.group, base_handle, tip_handle, target_handle,
                self.simIK.constraint_pose)
        except Exception as exc:  # pragma: no cover - version dependent
            raise IKError(f"Failed to set up simIK group: {exc}") from exc
        _log.info("simIK group ready (base=%d tip=%d target=%d)",
                  base_handle, tip_handle, target_handle)

    def _handle(self) -> None:
        """Solve the group (tries both the new and legacy API names)."""
        try:
            self.simIK.handleGroups(self.env, [self.group])
        except AttributeError:  # pragma: no cover - older API
            self.simIK.handleGroup(self.env, self.group)

    def move_to(self, pose_world: Sequence[float]) -> None:
        """Set the target dummy to ``pose_world`` and solve the chain."""
        self.sim.setObjectPose(self.target, list(pose_world), -1)
        self._handle()

    def sync_target_to_tip(self) -> None:
        """Reset the target dummy to the current tip pose (avoids an initial jump)."""
        pose = self.sim.getObjectPose(self.tip, -1)
        self.sim.setObjectPose(self.target, pose, -1)
