"""CoppeliaSim ZeroMQ Remote API bridge.

Purpose
-------
Single, well-documented wrapper around the CoppeliaSim ZMQ Remote API so the rest
of the code never touches the raw ``sim`` handle directly. Provides connection
management, stepped-mode control, object-handle lookup, joint read/write, gripper
actuation and vision-sensor image capture (returned as a numpy BGR image).

Decentralization contract
--------------------------
The class :class:`VisionOnlyBridge` is a *restricted* view handed to Robot B. It
exposes **only** the ability to (a) read images from Robot B's own vision sensor
and (b) read/command Robot B's own joints. It deliberately does **not** expose
object-handle lookup or pose queries, so Robot B cannot, even by accident, read
Robot A's state or the object's ground-truth pose. This enforces the
"vision is the only communication channel" requirement at the API boundary.

Notes
-----
This module imports ``coppeliasim_zmqremoteapi_client`` lazily inside
:meth:`SimBridge.connect` so that the platform-independent modules (kinematics,
planning, vision on synthetic images) can be imported and unit-tested on machines
without CoppeliaSim installed.
"""

from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

import numpy as np

from config import CONFIG, ConnectionConfig
from utilities.exceptions import SimConnectionError
from utilities.logger import get_logger

_log = get_logger("SimBridge")


class SimBridge:
    """Owns the connection to CoppeliaSim and all privileged scene operations."""

    def __init__(self, cfg: Optional[ConnectionConfig] = None) -> None:
        self.cfg = cfg or CONFIG.connection
        self.client = None
        self.sim = None
        self._connected = False

    # --------------------------------------------------------------------- #
    # Connection / lifecycle
    # --------------------------------------------------------------------- #
    def connect(self) -> "SimBridge":
        """Open the ZMQ Remote API connection and acquire the ``sim`` object."""
        try:
            from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        except ImportError as exc:  # pragma: no cover - environment dependent
            raise SimConnectionError(
                "coppeliasim_zmqremoteapi_client not installed. "
                "Install requirements.txt and ensure CoppeliaSim is running."
            ) from exc
        try:
            self.client = RemoteAPIClient(host=self.cfg.host, port=self.cfg.port)
            self.sim = self.client.require("sim")
        except Exception as exc:  # pragma: no cover - environment dependent
            raise SimConnectionError(
                f"Could not connect to CoppeliaSim at {self.cfg.host}:{self.cfg.port}. "
                "Is the simulator running with the ZMQ Remote API enabled?"
            ) from exc
        self._connected = True
        _log.info("Connected to CoppeliaSim at %s:%d", self.cfg.host, self.cfg.port)
        return self

    def set_stepping(self, enabled: bool) -> None:
        """Enable/disable synchronous stepped mode."""
        self.sim.setStepping(enabled)

    def start(self) -> None:
        self.sim.startSimulation()
        _log.info("Simulation started")

    def step(self) -> None:
        """Advance one simulation step (stepped mode)."""
        self.sim.step()

    def stop(self) -> None:
        try:
            self.sim.stopSimulation()
            _log.info("Simulation stopped")
        except Exception:  # pragma: no cover
            pass

    def sim_time(self) -> float:
        return float(self.sim.getSimulationTime())

    # --------------------------------------------------------------------- #
    # Handles & objects
    # --------------------------------------------------------------------- #
    def get_handle(self, path: str) -> int:
        """Resolve an object handle by its scene path/alias (e.g. ``/UR5``)."""
        return self.sim.getObject(path)

    def try_get_handle(self, path: str) -> Optional[int]:
        try:
            return self.sim.getObject(path)
        except Exception:
            return None

    def get_object_pose(self, handle: int, relative_to: int = -1) -> np.ndarray:
        """Return [x,y,z,qx,qy,qz,qw] pose of an object (privileged; A-side only)."""
        return np.asarray(self.sim.getObjectPose(handle, relative_to), dtype=float)

    def set_object_pose(self, handle: int, pose: Sequence[float],
                        relative_to: int = -1) -> None:
        self.sim.setObjectPose(handle, list(pose), relative_to)

    def get_object_position(self, handle: int, relative_to: int = -1) -> np.ndarray:
        return np.asarray(self.sim.getObjectPosition(handle, relative_to), dtype=float)

    def set_object_position(self, handle: int, position, relative_to: int = -1) -> None:
        self.sim.setObjectPosition(handle, list(map(float, position)), relative_to)

    # --------------------------------------------------------------------- #
    # Joints
    # --------------------------------------------------------------------- #
    def get_joint_position(self, joint_handle: int) -> float:
        return float(self.sim.getJointPosition(joint_handle))

    def get_joint_positions(self, joint_handles: Sequence[int]) -> np.ndarray:
        return np.array([self.get_joint_position(h) for h in joint_handles])

    def set_joint_target_position(self, joint_handle: int, value: float) -> None:
        self.sim.setJointTargetPosition(joint_handle, float(value))

    def set_joint_target_positions(self, joint_handles: Sequence[int],
                                   values: Sequence[float]) -> None:
        for h, v in zip(joint_handles, values):
            self.sim.setJointTargetPosition(h, float(v))

    def set_joint_target_velocity(self, joint_handle: int, value: float) -> None:
        self.sim.setJointTargetVelocity(joint_handle, float(value))

    def set_joint_target_velocities(self, joint_handles: Sequence[int],
                                    values: Sequence[float]) -> None:
        for h, v in zip(joint_handles, values):
            self.sim.setJointTargetVelocity(h, float(v))

    # --------------------------------------------------------------------- #
    # Vision sensor
    # --------------------------------------------------------------------- #
    def get_image(self, sensor_handle: int) -> np.ndarray:
        """Capture an image from a vision sensor as an HxWx3 uint8 BGR array.

        CoppeliaSim returns a byte buffer plus resolution; the buffer is RGB and
        vertically flipped relative to image convention, so we reshape, flip, and
        convert to BGR for OpenCV consumers.
        """
        buf, res = self.sim.getVisionSensorImg(sensor_handle)
        w, h = int(res[0]), int(res[1])
        img = np.frombuffer(buf, dtype=np.uint8).reshape(h, w, 3)
        img = np.flipud(img)                         # CoppeliaSim origin is bottom-left
        return img[:, :, ::-1].copy()                # RGB -> BGR for OpenCV

    # --------------------------------------------------------------------- #
    # Restricted view
    # --------------------------------------------------------------------- #
    def vision_only_view(self, sensor_handle: int,
                         joint_handles: Sequence[int]) -> "VisionOnlyBridge":
        """Return a restricted bridge exposing only vision + own-joint access."""
        return VisionOnlyBridge(self, sensor_handle, list(joint_handles))


class VisionOnlyBridge:
    """Restricted bridge for Robot B enforcing the vision-only contract.

    Robot B receives an instance of this class instead of the full :class:`SimBridge`.
    It can read camera images and read/command its *own* joints, and nothing else.
    Any attempt to reach object/pose queries is simply not part of the surface.
    """

    def __init__(self, parent: SimBridge, sensor_handle: int,
                 joint_handles: List[int]) -> None:
        self._parent = parent
        self._sensor = sensor_handle
        self._joints = joint_handles

    # Vision (the ONLY channel carrying information about Robot A / the object).
    def get_image(self) -> np.ndarray:
        return self._parent.get_image(self._sensor)

    # Robot B's own proprioception & actuation.
    def get_joint_positions(self) -> np.ndarray:
        return self._parent.get_joint_positions(self._joints)

    def set_joint_target_positions(self, values: Sequence[float]) -> None:
        self._parent.set_joint_target_positions(self._joints, values)

    def set_joint_target_velocities(self, values: Sequence[float]) -> None:
        self._parent.set_joint_target_velocities(self._joints, values)

    @property
    def n_joints(self) -> int:
        return len(self._joints)
