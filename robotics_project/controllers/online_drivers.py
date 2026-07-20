"""Online (CoppeliaSim) controllers driven by the simulator's native IK.

Why these exist
---------------
The offline controllers (`robot_a.py`, `robot_b.py`) use an analytic DH model. Inside
CoppeliaSim the *shipped* UR5/Panda models can define joint zero-offsets and axis
directions differently, so analytic joint commands may send the real arm to the wrong
pose. These online drivers instead command **Cartesian targets** and let CoppeliaSim's
native ``simIK`` solve the joints against the true model geometry — convention-free and
reliable regardless of the DH details.

- :class:`OnlineRobotA` — moves the UR5 tip through pick/transfer/pattern Cartesian
  waypoints (world frame) and drives the object to ride with the gripper once grasped.
- :class:`OnlineRobotB` — a **vision-only** visual-aiming servo: from the image-feature
  error it applies incremental camera pose changes (yaw/pitch to centre the object,
  approach/retreat for standoff), realised through the Panda's native IK. It never
  reads Robot A's state or the object pose — only the camera image.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Tuple

import numpy as np

from config import CONFIG
from controllers.ibvs_controller import IBVSController  # noqa: F401 (documented link)
from planning.interpolators import quintic
from planning.motion_patterns import MotionPatternGenerator
from utilities.coppelia_ik import CoppeliaIK
from utilities.logger import get_logger
from utilities.transforms import (pose7, quaternion_to_matrix, rpy_to_matrix,
                                   matrix_to_quaternion)
from vision.vision_pipeline import VisionPipeline

_log = get_logger("OnlineDrivers")

_TOOL_RPY = (np.pi, 0.0, 0.0)      # downward-pointing gripper


class PhaseA(str, Enum):
    PICK = "pick_and_transfer"
    PATTERN = "motion_pattern"


@dataclass
class _Keyframe:
    t: float
    pos: np.ndarray


class OnlineRobotA:
    """UR5 pick/transfer/pattern via Cartesian targets + native IK."""

    def __init__(self, bridge, base_handle: int, tip_handle: int,
                 target_handle: int) -> None:
        self.bridge = bridge
        self.ik = CoppeliaIK(bridge, base_handle, tip_handle, target_handle)
        self.pattern = MotionPatternGenerator()
        self.grasp_time = 4.0
        self.pattern_start = 10.0
        self._holding = False

        pick = np.asarray(CONFIG.obj.pickup_position, dtype=float)
        above = pick + np.array([0.0, 0.0, 0.18])
        at = pick + np.array([0.0, 0.0, CONFIG.obj.size[2] / 2.0 + 0.01])
        sync = self.pattern.position(0.0)
        above_sync = sync + np.array([0.0, 0.0, 0.15])
        start = self.bridge.get_object_position(tip_handle)   # current tip (own)
        # Keyframes (time, world position); orientation is fixed downward.
        self._keys: List[_Keyframe] = [
            _Keyframe(0.0, start), _Keyframe(2.5, above), _Keyframe(4.0, at),
            _Keyframe(5.5, above), _Keyframe(8.5, above_sync),
            _Keyframe(10.0, sync),
        ]
        self.ik.sync_target_to_tip()

    def _interp_position(self, t: float) -> np.ndarray:
        keys = self._keys
        if t <= keys[0].t:
            return keys[0].pos
        for i in range(len(keys) - 1):
            k0, k1 = keys[i], keys[i + 1]
            if k0.t <= t <= k1.t:
                s, _, _ = quintic(t - k0.t, k1.t - k0.t)
                return k0.pos + s * (k1.pos - k0.pos)
        return keys[-1].pos

    def update(self, t: float) -> Tuple[PhaseA, bool, np.ndarray]:
        if t < self.pattern_start:
            pos = self._interp_position(t)
            phase = PhaseA.PICK
        else:
            pos = self.pattern.position(t - self.pattern_start)
            phase = PhaseA.PATTERN
        self.ik.move_to(pose7(pos, _TOOL_RPY))
        if not self._holding and t >= self.grasp_time:
            self._holding = True
            _log.info("Robot A grasped object at t=%.1fs", t)
        return phase, self._holding, pos


class OnlineRobotB:
    """Vision-only visual-aiming tracker for the Panda via native IK.

    Control (all derived from the image alone):
      - horizontal centroid error -> yaw the camera about its vertical axis,
      - vertical centroid error   -> pitch about its horizontal axis,
      - apparent-size error        -> translate along the optical axis (standoff).
    Increments are applied to the current tip pose and realised by native IK.
    """

    def __init__(self, bridge, base_handle: int, tip_handle: int,
                 target_handle: int, sensor_handle: int, dt: float,
                 grace_frames: int = 20) -> None:
        self.bridge = bridge
        self.sim = bridge.sim
        self.tip = tip_handle
        self.sensor = sensor_handle
        self.ik = CoppeliaIK(bridge, base_handle, tip_handle, target_handle)
        self.vision = VisionPipeline(dt)
        self.camera = self.vision.camera
        self.ctrl = CONFIG.control
        self.grace = grace_frames
        self._lost = 0
        self.ik.sync_target_to_tip()

    def _get_image(self) -> np.ndarray:
        return self.bridge.get_image(self.sensor)

    def update(self, t: float):
        image = self._get_image()
        res = self.vision.process(image, t)
        det = res.detection
        if not det.found and res.filtered_centroid_px is None:
            self._lost += 1
            return {"detected": False, "pixel_error": float("nan")}
        self._lost = 0

        centroid = (res.filtered_centroid_px if res.filtered_centroid_px is not None
                    else det.centroid_px)
        # Normalised image errors (image centre = 0).
        ex = (centroid[0] - self.camera.cx) / self.camera.cx
        ey = (centroid[1] - self.camera.cy) / self.camera.cy
        size_frac = det.apparent_size_px / float(self.camera.height)
        e_size = size_frac - self.ctrl.desired_object_height_frac

        # Incremental camera motion (vision-only), clamped for stability.
        lim = self.ctrl.online_step_limit
        dyaw = float(np.clip(-self.ctrl.online_aim_yaw_gain * ex, -lim, lim))
        dpitch = float(np.clip(self.ctrl.online_aim_pitch_gain * ey, -lim, lim))
        dz = float(np.clip(-self.ctrl.online_approach_gain * e_size, -lim, lim))

        # Apply increment in the current tip frame, then command via native IK.
        pose = self.sim.getObjectPose(self.tip, -1)            # own EE (proprioception)
        p = np.array(pose[:3])
        R = quaternion_to_matrix(pose[3:])
        # Rotate about tip X (pitch) and tip Y (yaw); translate along tip Z.
        R_delta = rpy_to_matrix(dpitch, dyaw, 0.0)
        R_new = R @ R_delta
        p_new = p + R @ np.array([0.0, 0.0, dz])
        q_new = matrix_to_quaternion(R_new)
        self.ik.move_to([p_new[0], p_new[1], p_new[2], *q_new])

        pixel_err = float(np.hypot(centroid[0] - self.camera.cx,
                                   centroid[1] - self.camera.cy))
        return {"detected": bool(det.found), "pixel_error": pixel_err}
