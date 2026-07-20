"""Programmatic CoppeliaSim scene construction via the ZMQ Remote API.

Purpose
-------
Build the entire dual-arm scene at runtime so the project is fully reproducible with
``python main.py`` and needs no hand-authored ``.ttt`` file. The builder:

1. creates a floor and two tables,
2. loads the UR5 (Robot A) and Franka Panda (Robot B) from CoppeliaSim's model
   library and positions them facing each other,
3. spawns the coloured / marked object on Robot A's table,
4. attaches a vision sensor to Robot B's end-effector,
5. creates dummy reference frames, collision collections and IK-ready handles.

Returned handles
----------------
:class:`SceneHandles` bundles every handle the controllers need. Joints are read with
``sim.getObjectsInTree(base, sim.object_joint_type)``, which is robust to the model's
internal naming across CoppeliaSim versions.

Notes
-----
This module talks to a live simulator and therefore cannot execute in an environment
without CoppeliaSim; it is written strictly to the documented ZMQ Remote API. The
vision-sensor creation parameters follow the CoppeliaSim 4.x ``createVisionSensor``
signature; if a future API differs, only :meth:`_create_vision_sensor` needs adjusting.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from config import CONFIG
from utilities.exceptions import SceneBuildError
from utilities.logger import get_logger
from utilities.sim_bridge import SimBridge

_log = get_logger("SceneBuilder")


@dataclass
class SceneHandles:
    """Handles for every scene object the controllers interact with."""

    ur5_base: int
    ur5_joints: List[int]
    panda_base: int
    panda_joints: List[int]
    vision_sensor: int
    obj: int
    gripper_tip: int
    panda_tip: int
    ur5_target: int
    panda_target: int
    sync_dummy: int
    extras: dict = field(default_factory=dict)


class SceneBuilder:
    """Construct the scene and return its handles."""

    def __init__(self, bridge: SimBridge) -> None:
        self.bridge = bridge
        self.sim = bridge.sim

    # ------------------------------------------------------------------ #
    # Primitive helpers
    # ------------------------------------------------------------------ #
    def _cuboid(self, size, position, color=None, mass=0.0, static=True,
                respondable=False) -> int:
        opts = 0
        if not respondable:
            opts |= 8          # bit3: not respondable
        if static:
            opts |= 16         # bit4: static
        h = self.sim.createPrimitiveShape(self.sim.primitiveshape_cuboid,
                                          list(size), opts)
        self.sim.setObjectPosition(h, -1, list(position))
        if mass > 0:
            self.sim.setShapeMass(h, mass)
        if color is not None:
            self.sim.setShapeColor(h, None,
                                   self.sim.colorcomponent_ambient_diffuse,
                                   list(color))
        return h

    # ------------------------------------------------------------------ #
    def _load_model(self, rel_path: str, alternates=()) -> int:
        """Load a model, trying ``rel_path`` then any ``alternates`` (filenames vary
        across CoppeliaSim versions). ``sim.loadModel`` raises on a missing file, so
        each candidate is guarded."""
        resources = self.sim.getStringParam(self.sim.stringparam_resourcesdir)
        candidates = [rel_path] + [a for a in alternates if a != rel_path]
        tried = []
        for rel in candidates:
            full = f"{resources}/models/{rel}"
            tried.append(full)
            try:
                handle = self.sim.loadModel(full)
            except Exception:
                continue
            if handle is not None and handle >= 0:
                _log.info("Loaded model: %s", full)
                return handle
        raise SceneBuildError("Could not load model. Tried:\n  " + "\n  ".join(tried)
                              + "\nSet CONFIG.<robot>.model_path to the correct filename.")

    def _joints_in_tree(self, base: int) -> List[int]:
        joints = self.sim.getObjectsInTree(base, self.sim.object_joint_type, 0)
        if not joints:
            raise SceneBuildError(f"No joints found under handle {base}")
        return list(joints)

    def _create_vision_sensor(self, parent: int) -> int:
        """Create an end-effector vision sensor looking along the tool axis."""
        w, h = CONFIG.camera.resolution
        view_angle = np.deg2rad(CONFIG.camera.fov_horizontal_deg)
        # options bit0=1 -> explicit handling; intParams=[resx,resy,0,0]
        int_params = [int(w), int(h), 0, 0]
        # floatParams: near, far, view angle, sensor x-size, then reserved/null colour.
        float_params = [CONFIG.camera.near_clip, CONFIG.camera.far_clip,
                        float(view_angle), 0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        sensor = self.sim.createVisionSensor(1, int_params, float_params)
        self.sim.setObjectParent(sensor, parent, True)
        # Mount on the flange; a CoppeliaSim vision sensor looks along its -Z, so the
        # configured mount_rpy (default pi about X) points it forward along the tool.
        self.sim.setObjectPosition(sensor, parent, list(CONFIG.camera.mount_offset))
        self.sim.setObjectOrientation(sensor, parent, list(CONFIG.camera.mount_rpy))
        self.sim.setObjectAlias(sensor, "RobotB_Camera")
        return sensor

    def _add_floating_view(self, sensor: int) -> None:
        """Show a floating view of the camera in the GUI (like the demo inset)."""
        if not CONFIG.camera.show_floating_view:
            return
        try:
            view = self.sim.floatingViewAdd(0.82, 0.82, 0.3, 0.3, 0)
            self.sim.adjustView(view, sensor, 64)   # associate view with the sensor
            _log.info("Floating camera view added")
        except Exception as exc:  # pragma: no cover - GUI/version dependent
            _log.warning("Could not add floating view: %s", exc)

    def _resolve_tip(self, base: int, joints: List[int]) -> int:
        """Best-effort resolution of the end-effector tip/connection dummy."""
        dummies = self.sim.getObjectsInTree(base, self.sim.object_dummy_type, 0)
        for d in dummies:
            alias = self.sim.getObjectAlias(d, 1).lower()
            if "connection" in alias or "tip" in alias or "attach" in alias:
                return d
        # Fallback: create a tip dummy on the last joint.
        tip = self.sim.createDummy(0.02)
        self.sim.setObjectParent(tip, joints[-1], True)
        self.sim.setObjectPosition(tip, joints[-1], [0.0, 0.0, 0.08])
        return tip

    # ------------------------------------------------------------------ #
    def build(self) -> SceneHandles:
        """Construct the full scene; returns the handle bundle."""
        _log.info("Building scene ...")

        # Floor and tables.
        self._cuboid((3.0, 3.0, 0.02), (0.7, 0.0, 0.0), color=(0.4, 0.4, 0.4))
        table_h = CONFIG.ur5.base_position[2]
        self._cuboid((0.6, 0.6, 0.02),
                     (CONFIG.ur5.base_position[0], CONFIG.ur5.base_position[1],
                      table_h - 0.01), color=(0.6, 0.5, 0.3))
        self._cuboid((0.6, 0.6, 0.02),
                     (CONFIG.panda.base_position[0], CONFIG.panda.base_position[1],
                      table_h - 0.01), color=(0.6, 0.5, 0.3))

        # Robot A: UR5.
        ur5 = self._load_model(CONFIG.ur5.model_path, CONFIG.ur5.model_alternates)
        self.sim.setObjectPosition(ur5, -1, list(CONFIG.ur5.base_position))
        self.sim.setObjectOrientation(ur5, -1, list(CONFIG.ur5.base_orientation_rpy))
        ur5_joints = self._joints_in_tree(ur5)
        gripper_tip = self._resolve_tip(ur5, ur5_joints)

        # Robot B: Franka Panda + end-effector vision sensor.
        panda = self._load_model(CONFIG.panda.model_path,
                                 CONFIG.panda.model_alternates)
        self.sim.setObjectPosition(panda, -1, list(CONFIG.panda.base_position))
        self.sim.setObjectOrientation(panda, -1,
                                      list(CONFIG.panda.base_orientation_rpy))
        panda_joints = self._joints_in_tree(panda)
        panda_tip = self._resolve_tip(panda, panda_joints)
        vision = self._create_vision_sensor(panda_tip)
        self._add_floating_view(vision)

        # Object on Robot A's table. Kinematic (static, non-respondable) so it does
        # NOT fall under gravity and can be driven to ride with the gripper tip on
        # grasp -- physics-based grasping is unreliable for this kinematic demo.
        obj = self._cuboid(CONFIG.obj.size, CONFIG.obj.pickup_position,
                           color=CONFIG.obj.color_rgb, mass=0.0,
                           static=True, respondable=False)
        self.sim.setObjectAlias(obj, "TrackedObject")

        # Sync-point reference dummy.
        sync = self.sim.createDummy(0.03)
        self.sim.setObjectPosition(sync, -1, list(CONFIG.motion.center))
        self.sim.setObjectAlias(sync, "SyncTarget")

        # IK target dummies (free dummies the native simIK chains track). Initialised
        # at each arm's current tip pose to avoid an initial jump.
        ur5_target = self.sim.createDummy(0.02)
        self.sim.setObjectPose(ur5_target, self.sim.getObjectPose(gripper_tip, -1), -1)
        self.sim.setObjectAlias(ur5_target, "UR5_IKTarget")
        panda_target = self.sim.createDummy(0.02)
        self.sim.setObjectPose(panda_target, self.sim.getObjectPose(panda_tip, -1), -1)
        self.sim.setObjectAlias(panda_target, "Panda_IKTarget")

        # Collision collection: everything vs. the object (for collision monitoring).
        extras = {}
        try:
            coll = self.sim.createCollection(0)
            self.sim.addItemToCollection(coll, self.sim.handle_all, -1, 0)
            extras["collision_collection"] = coll
        except Exception:  # pragma: no cover - version dependent
            _log.warning("Collision collection not created (API mismatch)")

        _log.info("Scene built: UR5(%d joints), Panda(%d joints), sensor=%d, obj=%d",
                  len(ur5_joints), len(panda_joints), vision, obj)
        return SceneHandles(
            ur5_base=ur5, ur5_joints=ur5_joints,
            panda_base=panda, panda_joints=panda_joints,
            vision_sensor=vision, obj=obj, gripper_tip=gripper_tip,
            panda_tip=panda_tip, ur5_target=ur5_target, panda_target=panda_target,
            sync_dummy=sync, extras=extras,
        )
