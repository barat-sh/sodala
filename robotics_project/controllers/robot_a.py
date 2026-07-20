"""Robot A controller: UR5 pick, transfer and motion-pattern generation.

Purpose
-------
Drive the UR5 (Robot A) through the assignment's Phase-2/Phase-3 workflow:

    HOME -> APPROACH -> DESCEND -> GRASP -> LIFT -> TRANSFER -> SYNC -> PATTERN

Phases HOME..SYNC are a precomputed point-to-point joint trajectory through Cartesian
waypoints (via :class:`~planning.planner.WaypointPlanner`); the gripper closes at the
GRASP waypoint. The PATTERN phase then streams the prescribed object motion (circle /
Lissajous / ...) by solving IK for each pattern sample in real time.

Design
------
``update(t)`` is a pure, time-driven step returning the joint command, the current
phase and whether the gripper is holding the object. This makes Robot A trivial to
run inside the stepped-simulation loop and to unit-test offline (no sim required).

Optimality
----------
The pre-pattern segment durations can be produced by the time-optimal planner (see
``config``/``optimization``) instead of the fixed default, giving the time-optimal
pick-and-transfer requested by the brief; the naive baseline uses fixed durations.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Tuple

import numpy as np

from config import CONFIG
from controllers.gripper import Gripper
from kinematics.ur5_kin import UR5Kinematics
from optimization.time_optimal import TimeOptimalPlanner
from planning.motion_patterns import MotionPatternGenerator
from planning.planner import WaypointPlanner
from planning.trajectory import Trajectory
from utilities.logger import get_logger
from utilities.transforms import invert_transform, make_transform

_log = get_logger("RobotA")


class Phase(str, Enum):
    PICK = "pick_and_transfer"     # HOME..SYNC (precomputed trajectory)
    PATTERN = "motion_pattern"     # streaming prescribed motion


@dataclass
class RobotAState:
    q: np.ndarray
    phase: Phase
    holding: bool
    ee_position: np.ndarray


class RobotA:
    """UR5 pick-transfer-and-motion-pattern controller."""

    # Downward-pointing tool orientation (z-axis down) for top grasp & holding.
    _TOOL_RPY = (np.pi, 0.0, 0.0)

    def __init__(self, bridge=None, joint_handles=None, gripper: Optional[Gripper] = None,
                 time_optimal: bool = False) -> None:
        self.bridge = bridge
        self.joint_handles = joint_handles
        self.kin = UR5Kinematics()
        self.planner = WaypointPlanner(self.kin.robot, self.kin._ik)
        self.gripper = gripper or Gripper()
        self.pattern = MotionPatternGenerator()
        self.time_optimal = time_optimal

        # World<->base transform: FK/IK operate in the UR5 base frame, but scene
        # waypoints (pickup, sync point) are given in world coordinates.
        self._T_world_base = make_transform(CONFIG.ur5.base_position,
                                            CONFIG.ur5.base_orientation_rpy)
        self._T_base_world = invert_transform(self._T_world_base)

        self.q_home = np.asarray(CONFIG.ur5.home_config, dtype=float)
        self._pick_traj: Optional[Trajectory] = None
        self._grasp_time = 0.0
        self._pattern_start_q: Optional[np.ndarray] = None
        self._holding = False
        self._build_pick_trajectory()

    # ------------------------------------------------------------------ #
    def _pose(self, position_world) -> np.ndarray:
        """Build an EE target pose (downward tool) from a *world* position and
        express it in the UR5 base frame for IK/FK."""
        T_world = make_transform(position_world, self._TOOL_RPY)
        return self._T_base_world @ T_world

    def _waypoints(self) -> Tuple[List[np.ndarray], List[float], int]:
        """Cartesian waypoint poses, per-segment durations, and grasp-segment index."""
        pick = np.asarray(CONFIG.obj.pickup_position, dtype=float)
        above = pick + np.array([0.0, 0.0, 0.18])
        at = pick + np.array([0.0, 0.0, CONFIG.obj.size[2] / 2.0 + 0.02])
        sync = self.pattern.position(0.0)          # start of the motion pattern
        above_sync = sync + np.array([0.0, 0.0, 0.15])

        poses = [self._pose(above), self._pose(at), self._pose(above),
                 self._pose(above_sync), self._pose(sync)]
        # Segment durations: home->above, above->at, at->above(lift),
        # above->above_sync, above_sync->sync.
        durations = [2.5, 1.5, 1.5, 3.0, 1.5]
        grasp_segment = 1                          # gripper closes on reaching 'at'
        return poses, durations, grasp_segment

    def _maybe_time_optimal_durations(self, configs: List[np.ndarray],
                                      durations: List[float]) -> List[float]:
        if not self.time_optimal:
            return durations
        planner = TimeOptimalPlanner(CONFIG.ur5.max_joint_velocity,
                                     CONFIG.ur5.max_joint_acceleration)
        opt = []
        prev = self.q_home
        for q in configs:
            _, T = planner.plan(prev, q)
            opt.append(max(T, 0.2))
            prev = q
        return opt

    def _build_pick_trajectory(self) -> None:
        poses, durations, grasp_seg = self._waypoints()
        configs = self.planner.solve_waypoints(poses, self.q_home)
        durations = self._maybe_time_optimal_durations(configs, durations)
        self._pick_traj = self.planner.plan_waypoints(poses, self.q_home, durations)
        self._grasp_time = float(np.sum(durations[:grasp_seg + 1]))
        self._pattern_start_q = configs[-1]
        _log.info("Robot A pick trajectory built: %.2fs, grasp at %.2fs",
                  self._pick_traj.duration, self._grasp_time)

    # ------------------------------------------------------------------ #
    @property
    def pick_duration(self) -> float:
        return self._pick_traj.duration

    def _q_from_pick_traj(self, t: float) -> np.ndarray:
        idx = int(np.searchsorted(self._pick_traj.t, t))
        idx = min(idx, len(self._pick_traj) - 1)
        return self._pick_traj.q[idx]

    def update(self, t: float) -> RobotAState:
        """Return Robot A's joint command and state at simulation time ``t``."""
        if t <= self.pick_duration:
            q = self._q_from_pick_traj(t)
            if not self._holding and t >= self._grasp_time:
                self.gripper.close()
                self._holding = True
            phase = Phase.PICK
        else:
            tp = t - self.pick_duration
            target = self._pose(self.pattern.position(tp))
            seed = self._last_q if hasattr(self, "_last_q") else self._pattern_start_q
            res = self.kin.ik(target, q_seed=seed)
            q = res.q
            phase = Phase.PATTERN

        self._last_q = q
        if self.bridge is not None and self.joint_handles is not None:
            self.bridge.set_joint_target_positions(self.joint_handles, q)
        ee_world = (self._T_world_base @ self.kin.fk(q))[:3, 3]
        return RobotAState(q=q, phase=phase, holding=self._holding,
                           ee_position=ee_world)
