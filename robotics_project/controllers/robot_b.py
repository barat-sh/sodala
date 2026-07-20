"""Robot B controller: vision-only visual-servo tracking (Franka Panda).

Purpose
-------
Close Robot B's tracking loop using *only* camera images (the decentralization
contract). Each step:

    image -> vision pipeline -> IBVS camera velocity -> transform to base frame ->
    redundancy-resolved joint velocities -> saturated joint-velocity command

Robot B is constructed with a :class:`~utilities.sim_bridge.VisionOnlyBridge`, whose
surface exposes only image capture and Robot B's own joints -- it is *structurally*
impossible for this controller to read Robot A's joints, the object's ground-truth
pose, or any shared variable.

Camera-to-base velocity mapping
-------------------------------
The IBVS law outputs a twist in the camera frame. With the camera rigidly mounted on
the end-effector at a fixed transform ``T_ee_cam``, we rotate the twist into the base
frame using ``R_base_cam`` from forward kinematics and command it as the end-effector
twist (a rotation-only mapping; the small camera/EE lever-arm coupling is neglected,
which the DLS damping tolerates). Joint velocities follow from the Panda's
redundancy-resolved resolved-rate map.

Fault handling
--------------
A short grace period of dead-reckoned (Kalman-predicted) frames is tolerated on
detection loss; exceeding it raises :class:`~utilities.exceptions.TrackingLostError`,
which the main loop catches to hold position.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from config import CONFIG
from controllers.ibvs_controller import IBVSController
from controllers.joint_controller import VelocityJointController
from kinematics.panda_kin import PandaKinematics
from utilities.exceptions import TrackingLostError
from utilities.logger import get_logger
from vision.vision_pipeline import VisionPipeline

_log = get_logger("RobotB")


@dataclass
class RobotBState:
    q: np.ndarray
    dq: np.ndarray
    detected: bool
    pixel_error: float           # norm of centroid offset from image centre (px)
    feature_error: float         # norm of the IBVS feature error
    depth: float


class RobotB:
    """Vision-only IBVS tracking controller for the 7-DOF Panda."""

    def __init__(self, vision_bridge, dt: float, grace_frames: int = 10) -> None:
        self.bridge = vision_bridge           # VisionOnlyBridge (vision + own joints)
        self.dt = dt
        self.kin = PandaKinematics()
        self.vision = VisionPipeline(dt)
        self.camera = self.vision.camera
        self.ibvs = IBVSController()
        self.grace_frames = grace_frames
        self._lost = 0

        # Fixed camera mount on the end-effector (aligned with the EE frame).
        self.T_ee_cam = np.eye(4)

        self.ctrl = VelocityJointController(
            send_fn=vision_bridge.set_joint_target_velocities,
            v_max=np.asarray(CONFIG.panda.max_joint_velocity),
            q_lower=self.kin.robot.joint_lower,
            q_upper=self.kin.robot.joint_upper,
            saturation_frac=CONFIG.control.velocity_saturation_frac,
        )

    # ------------------------------------------------------------------ #
    def _camera_rotation(self, q: np.ndarray) -> np.ndarray:
        """Base<-camera rotation from FK and the fixed camera mount."""
        T_base_cam = self.kin.fk(q) @ self.T_ee_cam
        return T_base_cam[:3, :3]

    def update(self, t: float) -> RobotBState:
        """One vision-servo step. Returns Robot B's state; commands joint velocities."""
        image = self.bridge.get_image()
        result = self.vision.process(image, t)
        det = result.detection
        q = self.bridge.get_joint_positions()

        if not det.found and result.filtered_centroid_px is None:
            self._lost += 1
            self.ctrl.command(np.zeros(self.kin.robot.n), q)   # hold
            if self._lost > self.grace_frames:
                raise TrackingLostError(f"Object lost for {self._lost} frames")
            return RobotBState(q=q, dq=np.zeros(self.kin.robot.n), detected=False,
                               pixel_error=float("nan"), feature_error=float("nan"),
                               depth=float("nan"))
        self._lost = 0

        # Current feature s = [x, y, a] and its error e = s - s*.
        centroid = (result.filtered_centroid_px if result.filtered_centroid_px
                    is not None else det.centroid_px)
        x, y = self.camera.pixel_to_normalized(centroid)
        a = det.apparent_size_px / float(self.camera.height)
        s = np.array([x, y, a])
        e = result.feature_error
        depth = result.depth_estimate

        # IBVS camera twist -> base-frame EE twist -> joint velocities.
        v_cam = self.ibvs.camera_velocity(s, e, depth)
        R_bc = self._camera_rotation(q)
        v_base = np.concatenate([R_bc @ v_cam[:3], R_bc @ v_cam[3:]])
        dq = self.kin.resolved_rate(q, v_base)
        dq_cmd = self.ctrl.command(dq, q)

        pixel_err = float(np.linalg.norm(centroid - np.array([self.camera.cx,
                                                              self.camera.cy])))
        return RobotBState(q=q, dq=dq_cmd, detected=det.found,
                           pixel_error=pixel_err, feature_error=float(np.linalg.norm(e)),
                           depth=depth)
