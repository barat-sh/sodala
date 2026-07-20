"""Entry point: decentralized visual-guided dual-arm synchronization.

Runs the full task in one of two modes:

- ``--online``  : the real CoppeliaSim simulation over the ZMQ Remote API. Builds the
                  scene programmatically, then steps Robot A (pick/transfer/motion) and
                  Robot B (vision-only tracking) with NO shared state between them.
- ``--offline`` : a CoppeliaSim-free co-simulation. A synthetic pin-hole renderer
                  produces Robot B's camera frames from the robots' kinematics, closing
                  the visual-servoing loop in pure Python. This validates the control
                  stack and generates the tracking plots without a simulator/display.

Both modes share the controllers, vision pipeline, logging and plotting, so the offline
run exercises the identical code paths (except image acquisition).

Usage
-----
    python main.py --offline                 # runnable anywhere
    python main.py --online                  # requires a running CoppeliaSim
    python main.py --offline --pattern circle --duration 30
"""

from __future__ import annotations

import argparse
from typing import Optional

import numpy as np

from config import CONFIG, DetectionMode, MotionPattern
from controllers.gripper import Gripper
from controllers.robot_a import RobotA
from controllers.robot_b import RobotB
from kinematics.panda_kin import PandaKinematics
from utilities.exceptions import RoboticsError, TrackingLostError
from utilities.logger import DataLogger, get_logger
from utilities.synthetic_renderer import SyntheticRenderer
from utilities.transforms import invert_transform, make_transform

_log = get_logger("main")


# --------------------------------------------------------------------------- #
# Offline co-simulation bridge
# --------------------------------------------------------------------------- #
class OfflineBridge:
    """Vision-only bridge backed by a synthetic renderer (no CoppeliaSim).

    Mirrors the surface of :class:`~utilities.sim_bridge.VisionOnlyBridge`: image
    capture + Robot B's own joints. Robot B therefore cannot tell it apart from the
    real restricted bridge -- preserving the vision-only contract in offline runs too.
    """

    def __init__(self, dt: float) -> None:
        self.dt = dt
        self.kin = PandaKinematics()
        self.q = np.asarray(CONFIG.panda.home_config, dtype=float)
        self._dq = np.zeros(self.kin.robot.n)
        self.renderer = SyntheticRenderer()
        self.T_world_base = make_transform(CONFIG.panda.base_position,
                                           CONFIG.panda.base_orientation_rpy)
        self.T_ee_cam = np.eye(4)                    # matches RobotB's mount
        self.object_pos_world = np.asarray(CONFIG.obj.pickup_position, dtype=float)

    def camera_pose_world(self) -> np.ndarray:
        return self.T_world_base @ self.kin.fk(self.q) @ self.T_ee_cam

    # VisionOnlyBridge-compatible surface --------------------------------- #
    def get_image(self):
        return self.renderer.render(self.camera_pose_world(),
                                    self.object_pos_world, t=0.0)

    def get_joint_positions(self):
        return self.q.copy()

    def set_joint_target_velocities(self, values):
        self._dq = np.asarray(values, dtype=float)

    def set_joint_target_positions(self, values):
        self.q = np.asarray(values, dtype=float)

    def integrate(self):
        """Advance Robot B's joints by the last velocity command over one dt."""
        self.q = self.kin.robot.clamp(self.q + self._dq * self.dt)


# --------------------------------------------------------------------------- #
# Offline run
# --------------------------------------------------------------------------- #
def run_offline(duration: Optional[float] = None) -> DataLogger:
    dt = CONFIG.simulation.timestep_s
    duration = duration or CONFIG.simulation.max_duration_s
    logger = DataLogger()

    robot_a = RobotA(time_optimal=False)
    bridge = OfflineBridge(dt)
    robot_b = RobotB(bridge, dt=dt, grace_frames=int(1.0 / dt))

    _log.info("Offline co-simulation: dt=%.3fs, duration=%.1fs, pattern=%s",
              dt, duration, CONFIG.motion.pattern)

    n_steps = int(duration / dt)
    detections = 0
    for k in range(n_steps):
        t = k * dt
        st_a = robot_a.update(t)
        # The object rides with Robot A once grasped; otherwise it waits at pickup.
        bridge.object_pos_world = (st_a.ee_position if st_a.holding
                                   else np.asarray(CONFIG.obj.pickup_position))
        try:
            st_b = robot_b.update(t)
        except TrackingLostError as exc:
            _log.warning("t=%.2f: %s (holding position)", t, exc)
            st_b = None
        else:
            bridge.integrate()
            detections += int(st_b.detected)

        logger.log_step(
            t=round(t, 4), phase=st_a.phase.value, holding=int(st_a.holding),
            objx=st_a.ee_position[0], objy=st_a.ee_position[1], objz=st_a.ee_position[2],
            **{f"qa{i}": st_a.q[i] for i in range(len(st_a.q))},
            detected=int(st_b.detected) if st_b else 0,
            pixel_error=st_b.pixel_error if st_b else float("nan"),
            feature_error=st_b.feature_error if st_b else float("nan"),
            depth=st_b.depth if st_b else float("nan"),
            **({f"qb{i}": st_b.q[i] for i in range(len(st_b.q))} if st_b else {}),
        )

    _log.info("Offline run complete: %d/%d frames detected (%.1f%%)",
              detections, n_steps, 100.0 * detections / max(n_steps, 1))
    _finalize(logger, mode="offline", detections=detections, n_steps=n_steps)
    return logger


# --------------------------------------------------------------------------- #
# Online (CoppeliaSim) run
# --------------------------------------------------------------------------- #
def run_online(duration: Optional[float] = None) -> DataLogger:
    from scene.scene_builder import SceneBuilder
    from utilities.sim_bridge import SimBridge
    from controllers.online_drivers import OnlineRobotA, OnlineRobotB

    dt = CONFIG.simulation.timestep_s
    duration = duration or CONFIG.simulation.max_duration_s
    logger = DataLogger()

    bridge = SimBridge().connect()
    bridge.set_stepping(CONFIG.simulation.use_stepping)
    handles = SceneBuilder(bridge).build()

    # Both arms are driven through CoppeliaSim's native IK (convention-free), so the
    # UR5 reaches the object and the Panda points its camera regardless of how the
    # shipped models define their joint zeros.
    robot_a = OnlineRobotA(bridge, handles.ur5_base, handles.gripper_tip,
                           handles.ur5_target)
    robot_b = OnlineRobotB(bridge, handles.panda_base, handles.panda_tip,
                           handles.panda_target, handles.vision_sensor,
                           dt=dt, grace_frames=int(1.0 / dt))

    bridge.start()
    # Place the (kinematic) object at the pickup pose on Robot A's table.
    bridge.set_object_position(handles.obj, CONFIG.obj.pickup_position)
    detections = 0
    n_steps = int(duration / dt)
    try:
        for k in range(n_steps):
            t = k * dt
            phase, holding, _ = robot_a.update(t)
            # Once grasped, the object rides exactly with the real gripper tip.
            if holding:
                tip_pos = bridge.get_object_position(handles.gripper_tip)
                bridge.set_object_position(handles.obj, tip_pos)
            st_b = robot_b.update(t)
            detections += int(st_b["detected"])
            # Ground-truth object pose is read here ONLY for logging/metrics,
            # never passed to Robot B.
            obj_pos = bridge.get_object_position(handles.obj)
            logger.log_step(
                t=round(t, 4), phase=phase.value, holding=int(holding),
                objx=obj_pos[0], objy=obj_pos[1], objz=obj_pos[2],
                detected=int(st_b["detected"]),
                pixel_error=st_b["pixel_error"],
            )
            if k % int(2.0 / dt) == 0:      # ~every 2 s of sim time
                pe = st_b["pixel_error"]
                _log.info("t=%4.1fs | %-16s hold=%d | detected=%s pixel_err=%s",
                          t, phase.value, int(holding), st_b["detected"],
                          f"{pe:.0f}" if pe == pe else "n/a")
            bridge.step()
    finally:
        bridge.stop()
    _finalize(logger, mode="online", detections=detections, n_steps=n_steps)
    return logger


# --------------------------------------------------------------------------- #
def _finalize(logger: DataLogger, mode: str, detections: int, n_steps: int) -> None:
    from utilities.metrics import detection_rate, rmse
    recs = logger.records
    pix = [r["pixel_error"] for r in recs if r.get("pixel_error") == r.get("pixel_error")]
    summary = {
        "mode": mode,
        "pattern": str(CONFIG.motion.pattern),
        "detection_mode": str(CONFIG.vision.detection_mode),
        "n_steps": n_steps,
        "detection_rate": round(detection_rate([r["detected"] for r in recs]), 4),
        "pixel_error_rmse": round(rmse(pix), 3) if pix else None,
        "final_pixel_error": round(pix[-1], 3) if pix else None,
    }
    logger.save(summary)
    try:
        from plots.plots import generate_all
        generate_all(logger.records)
    except Exception as exc:  # pragma: no cover
        _log.warning("Plot generation skipped: %s", exc)
    _log.info("Summary: %s", summary)


# --------------------------------------------------------------------------- #
def _apply_cli(args) -> None:
    if args.pattern:
        CONFIG.motion.pattern = MotionPattern(args.pattern)
    if args.detection:
        CONFIG.vision.detection_mode = DetectionMode(args.detection)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--online", action="store_true",
                      help="Run in CoppeliaSim via the ZMQ Remote API")
    mode.add_argument("--offline", action="store_true",
                      help="Run the CoppeliaSim-free synthetic co-simulation")
    parser.add_argument("--pattern", choices=[p.value for p in MotionPattern])
    parser.add_argument("--detection", choices=[d.value for d in DetectionMode])
    parser.add_argument("--duration", type=float, default=None)
    args = parser.parse_args()
    _apply_cli(args)

    try:
        if args.online:
            run_online(args.duration)
        else:
            run_offline(args.duration)
    except RoboticsError as exc:
        _log.error("Run failed: %s", exc)
        raise


if __name__ == "__main__":
    main()
