"""High-level waypoint planner for Robot A's pick-and-place phases.

Purpose
-------
Convert a list of Cartesian end-effector pose waypoints (home -> above object ->
grasp -> lift -> transfer -> synchronization point) into a continuous joint-space
trajectory, solving IK at each waypoint (seeded from the previous solution for
branch continuity) and stitching quintic point-to-point segments between them.

Inputs / Outputs
----------------
``plan_waypoints(poses, durations)`` -> :class:`~planning.trajectory.Trajectory`
concatenated across all segments.

Limitations
-----------
Uses IK only at waypoints (not along each segment); the joint path between two IK
solutions is a straight line in joint space, which is smooth but not a straight
Cartesian line. This is appropriate for free-space transfer moves.
"""

from __future__ import annotations

from typing import List, Optional, Sequence

import numpy as np

from config import CONFIG
from kinematics.ik import DLSInverseKinematics
from kinematics.fk import DHRobot
from planning.trajectory import JointTrajectory, Trajectory
from utilities.exceptions import IKError
from utilities.logger import get_logger

_log = get_logger("Planner")


class WaypointPlanner:
    """Plan a joint-space trajectory through a sequence of Cartesian pose waypoints."""

    def __init__(self, robot: DHRobot, ik: Optional[DLSInverseKinematics] = None) -> None:
        self.robot = robot
        self.ik = ik or DLSInverseKinematics(robot, use_nullspace=(robot.n > 6))
        self.traj_gen = JointTrajectory()

    def solve_waypoints(self, poses: Sequence[np.ndarray],
                        q_start: Sequence[float]) -> List[np.ndarray]:
        """Return the joint configuration at each Cartesian pose waypoint."""
        configs: List[np.ndarray] = []
        seed = np.asarray(q_start, dtype=float)
        for i, T in enumerate(poses):
            res = self.ik.solve(T, q_seed=seed)
            if not res.success:
                raise IKError(f"Waypoint {i} unreachable (||e||={res.error_norm:.4g})")
            configs.append(res.q)
            seed = res.q                       # continuity: seed next from this one
        return configs

    def plan_waypoints(self, poses: Sequence[np.ndarray], q_start: Sequence[float],
                       durations: Optional[Sequence[float]] = None) -> Trajectory:
        """Plan and concatenate joint trajectories through all waypoints."""
        configs = self.solve_waypoints(poses, q_start)
        all_configs = [np.asarray(q_start, dtype=float)] + configs
        if durations is None:
            durations = [CONFIG.trajectory.default_duration_s] * (len(all_configs) - 1)
        segments: List[Trajectory] = []
        t_offset = 0.0
        for i in range(len(all_configs) - 1):
            seg = self.traj_gen.generate(all_configs[i], all_configs[i + 1],
                                         duration=durations[i])
            t = seg.t + t_offset
            if segments:                       # drop duplicate boundary sample
                t, q, qd, qdd = t[1:], seg.q[1:], seg.qd[1:], seg.qdd[1:]
            else:
                q, qd, qdd = seg.q, seg.qd, seg.qdd
            segments.append(Trajectory(t=t, q=q, qd=qd, qdd=qdd))
            t_offset = t[-1]
        return Trajectory(
            t=np.concatenate([s.t for s in segments]),
            q=np.concatenate([s.q for s in segments]),
            qd=np.concatenate([s.qd for s in segments]),
            qdd=np.concatenate([s.qdd for s in segments]),
        )
