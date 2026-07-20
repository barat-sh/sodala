"""Controller tests: IBVS convergence, Robot A phases, Robot B vision loop."""

import cv2
import numpy as np
import pytest

from config import CONFIG
from controllers.ibvs_controller import IBVSController
from controllers.robot_a import RobotA, Phase
from controllers.robot_b import RobotB
from kinematics.panda_kin import PandaKinematics


# --------------------------------------------------------------------------- #
# IBVS
# --------------------------------------------------------------------------- #
def test_ibvs_interaction_matrix_shape():
    L = IBVSController.interaction_matrix(0.1, -0.2, 0.25, 0.8)
    assert L.shape == (3, 6)


def test_ibvs_error_converges_in_feature_space():
    """Closed-loop feature simulation: e_dot = L v_c should drive e -> 0."""
    ibvs = IBVSController()
    s = np.array([0.3, -0.25, 0.15])       # current [x, y, a]
    s_des = np.array([0.0, 0.0, 0.25])      # centred + desired standoff
    Z = 0.8
    dt = 0.05
    for _ in range(400):
        e = s - s_des
        v = ibvs.camera_velocity(s, e, Z)
        L = ibvs.interaction_matrix(s[0], s[1], s[2], Z)
        s = s + (L @ v) * dt               # integrate true feature dynamics
    assert np.linalg.norm(s - s_des) < 1e-2


# --------------------------------------------------------------------------- #
# Robot A
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def robot_a():
    return RobotA()          # no bridge -> offline kinematic mode


def test_robot_a_builds_pick_trajectory(robot_a):
    assert robot_a.pick_duration > 0
    assert robot_a._pattern_start_q is not None


def test_robot_a_grasps_then_holds(robot_a):
    st0 = robot_a.update(0.1)
    assert st0.phase == Phase.PICK and not st0.holding
    st_after_grasp = robot_a.update(robot_a._grasp_time + 0.01)
    assert st_after_grasp.holding


def test_robot_a_enters_pattern_and_follows_it(robot_a):
    t = robot_a.pick_duration + 2.0
    st = robot_a.update(t)
    assert st.phase == Phase.PATTERN
    # End-effector should be near the commanded pattern point (IK residual small).
    target = robot_a.pattern.position(t - robot_a.pick_duration)
    assert np.linalg.norm(st.ee_position - target) < 5e-2


# --------------------------------------------------------------------------- #
# Robot B (vision loop with a fake vision-only bridge)
# --------------------------------------------------------------------------- #
class FakeVisionBridge:
    """Stand-in for VisionOnlyBridge: serves a synthetic image + own joints."""

    def __init__(self, image, q0):
        self._image = image
        self._q = np.asarray(q0, dtype=float)
        self.last_dq = None

    def get_image(self):
        return self._image

    def get_joint_positions(self):
        return self._q.copy()

    def set_joint_target_velocities(self, values):
        self.last_dq = np.asarray(values, dtype=float)

    def set_joint_target_positions(self, values):
        self._q = np.asarray(values, dtype=float)


def _red_square(cx, cy, size=80, shape=(480, 640)):
    img = np.full((shape[0], shape[1], 3), 30, dtype=np.uint8)
    h = size // 2
    cv2.rectangle(img, (cx - h, cy - h), (cx + h, cy + h), (30, 30, 220), -1)
    return img


def test_robot_b_produces_command_when_object_visible():
    q0 = np.asarray(CONFIG.panda.home_config)
    # Object to the right of image centre.
    bridge = FakeVisionBridge(_red_square(430, 240), q0)
    rb = RobotB(bridge, dt=0.05)
    st = rb.update(0.0)
    assert st.detected
    assert bridge.last_dq is not None
    assert np.linalg.norm(st.dq) > 0            # it actively servos
    assert st.pixel_error > 0


def test_robot_b_holds_and_raises_when_object_absent():
    from utilities.exceptions import TrackingLostError
    q0 = np.asarray(CONFIG.panda.home_config)
    bridge = FakeVisionBridge(np.full((480, 640, 3), 30, dtype=np.uint8), q0)
    rb = RobotB(bridge, dt=0.05, grace_frames=3)
    with pytest.raises(TrackingLostError):
        for k in range(10):
            rb.update(k * 0.05)
