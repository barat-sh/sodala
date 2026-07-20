"""Central configuration for the decentralized dual-arm synchronization project.

Purpose
-------
Single source of truth for every tunable parameter in the system. No other module
should contain hard-coded magic numbers; they import the relevant dataclass from
here instead. This keeps the code modular, reproducible and easy to sweep for
experiments (see ``tests/`` and ``optimization/compare.py``).

Design
------
Parameters are grouped into frozen-ish dataclasses by concern (connection, robots,
object, camera, vision, motion, control, trajectory, optimization, simulation,
logging, robustness). A single :data:`CONFIG` instance is created at import time
and consumed everywhere. Override at runtime by mutating fields on ``CONFIG`` or by
constructing a new :class:`Config` before the simulation starts.

Notes
-----
All lengths are in metres, angles in radians, times in seconds unless stated.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Tuple, List


# --------------------------------------------------------------------------- #
# Enumerations
# --------------------------------------------------------------------------- #
class DetectionMode(str, Enum):
    """Which vision front-end Robot B uses to localise the object."""

    COLOR = "color"      # HSV colour-blob detection (primary, matches CV pipeline)
    ARUCO = "aruco"      # ArUco marker + solvePnP for full 6-DOF pose


class MotionPattern(str, Enum):
    """Predefined motion patterns Robot A can execute while holding the object."""

    CIRCLE = "circle"
    ELLIPSE = "ellipse"
    LISSAJOUS = "lissajous"   # figure-eight / infinity
    INFINITY = "infinity"     # alias of a specific Lissajous
    SPIRAL = "spiral"
    HELIX = "helix"


# --------------------------------------------------------------------------- #
# Connection
# --------------------------------------------------------------------------- #
@dataclass
class ConnectionConfig:
    """ZeroMQ Remote API connection parameters."""

    host: str = "localhost"
    port: int = 23000            # default CoppeliaSim ZMQ Remote API port
    connect_timeout_s: float = 10.0


# --------------------------------------------------------------------------- #
# Robots
# --------------------------------------------------------------------------- #
@dataclass
class UR5Config:
    """Robot A: Universal Robots UR5, 6 DOF, with a parallel gripper."""

    name: str = "Robot A (UR5)"
    n_joints: int = 6
    # Model file, relative to CoppeliaSim's resources/models directory.
    model_path: str = "robots/non-mobile/UR5.ttm"
    # Fallback filenames tried if ``model_path`` is absent (varies by version).
    model_alternates: Tuple[str, ...] = (
        "robots/non-mobile/UR5.ttm",
        "robots/non-mobile/ur5.ttm",
        "robots/non-mobile/UR5e.ttm",
    )
    base_position: Tuple[float, float, float] = (0.0, 0.0, 0.7)   # on top of table A
    base_orientation_rpy: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    # Joint limits (rad). UR5 joints are +/- 2*pi mechanically; we clamp to +/- pi
    # for well-conditioned motion in this task.
    joint_lower: Tuple[float, ...] = (-3.14159,) * 6
    joint_upper: Tuple[float, ...] = (3.14159,) * 6
    max_joint_velocity: Tuple[float, ...] = (3.15, 3.15, 3.15, 3.20, 3.20, 3.20)  # rad/s
    max_joint_acceleration: Tuple[float, ...] = (10.0,) * 6                        # rad/s^2
    # Ready pose facing the +x workspace (above the pickup area, tool pointing down).
    home_config: Tuple[float, ...] = (0.3, -1.3, -2.0, -1.0, 1.57, 0.0)


@dataclass
class PandaConfig:
    """Robot B: Franka Emika Panda, 7 DOF, camera mounted on the end-effector."""

    name: str = "Robot B (Panda)"
    n_joints: int = 7
    model_path: str = "robots/non-mobile/Franka Emika Panda.ttm"
    # Fallback filenames tried if ``model_path`` is absent (varies by version).
    model_alternates: Tuple[str, ...] = (
        "robots/non-mobile/Franka Emika Panda.ttm",
        "robots/non-mobile/FrankaEmikaPanda.ttm",
        "robots/non-mobile/Franka.ttm",
        "robots/non-mobile/panda.ttm",
        "robots/non-mobile/Panda.ttm",
    )
    base_position: Tuple[float, float, float] = (1.4, 0.0, 0.7)   # facing Robot A
    base_orientation_rpy: Tuple[float, float, float] = (0.0, 0.0, 3.14159)  # yaw 180 deg
    # Official Panda joint limits (rad).
    joint_lower: Tuple[float, ...] = (-2.8973, -1.7628, -2.8973, -3.0718,
                                      -2.8973, -0.0175, -2.8973)
    joint_upper: Tuple[float, ...] = (2.8973, 1.7628, 2.8973, -0.0698,
                                      2.8973, 3.7525, 2.8973)
    max_joint_velocity: Tuple[float, ...] = (2.175, 2.175, 2.175, 2.175,
                                             2.610, 2.610, 2.610)   # rad/s
    max_joint_acceleration: Tuple[float, ...] = (15.0,) * 7          # rad/s^2
    # Ready pose that aims the end-effector camera at Robot A's workspace so the
    # object is inside the field of view at the start of tracking.
    home_config: Tuple[float, ...] = (-1.9776, 1.3636, 0.3756, -2.8236,
                                      1.4681, 1.8757, 0.6603)


@dataclass
class GripperConfig:
    """Parallel gripper mounted on Robot A."""

    open_width: float = 0.08        # m
    close_width: float = 0.0        # m
    grip_force: float = 40.0        # N
    actuation_time_s: float = 0.6


# --------------------------------------------------------------------------- #
# Object
# --------------------------------------------------------------------------- #
@dataclass
class ObjectConfig:
    """The known object grasped and moved by Robot A."""

    shape: str = "cuboid"
    size: Tuple[float, float, float] = (0.05, 0.05, 0.05)   # m
    mass: float = 0.05                                       # kg
    # Colour used by the HSV detector (this is the *true* colour applied in-scene).
    color_rgb: Tuple[float, float, float] = (0.9, 0.2, 0.15)   # red
    # Marker used by the ArUco detector.
    aruco_dictionary: str = "DICT_4X4_50"
    aruco_id: int = 0
    aruco_marker_length: float = 0.04    # m (physical marker edge length)
    # Initial pose on Robot A's table (world frame).
    pickup_position: Tuple[float, float, float] = (0.35, 0.0, 0.75)


# --------------------------------------------------------------------------- #
# Camera
# --------------------------------------------------------------------------- #
@dataclass
class CameraConfig:
    """Vision sensor mounted on Robot B's end-effector.

    The intrinsic matrix is derived from resolution and horizontal FOV using a
    pin-hole model (see ``vision/camera.py``).
    """

    resolution: Tuple[int, int] = (640, 480)       # (width, height) px
    fov_horizontal_deg: float = 60.0
    near_clip: float = 0.01
    far_clip: float = 10.0
    # Perspective (True) vs orthographic (False).
    perspective: bool = True
    # Orientation (rad, relative to the end-effector tip) of the vision sensor.
    # A CoppeliaSim vision sensor looks along its -Z axis, so a pi rotation about X
    # points it forward along the tool's +Z (toward the workspace). Flip if the
    # camera faces the wrong way in your CoppeliaSim version.
    mount_rpy: Tuple[float, float, float] = (3.14159, 0.0, 0.0)
    mount_offset: Tuple[float, float, float] = (0.0, 0.0, 0.05)
    # Show a floating view of the camera in the CoppeliaSim GUI (like the demo inset).
    show_floating_view: bool = True


# --------------------------------------------------------------------------- #
# Vision
# --------------------------------------------------------------------------- #
@dataclass
class VisionConfig:
    """Computer-vision pipeline parameters."""

    detection_mode: DetectionMode = DetectionMode.COLOR
    # HSV thresholds for the red object. Red wraps around H=0/180, so the color
    # detector supports two ranges; the second is optional.
    hsv_lower_1: Tuple[int, int, int] = (0, 120, 70)
    hsv_upper_1: Tuple[int, int, int] = (10, 255, 255)
    hsv_lower_2: Tuple[int, int, int] = (170, 120, 70)
    hsv_upper_2: Tuple[int, int, int] = (180, 255, 255)
    morph_kernel_size: int = 5
    morph_iterations: int = 2
    min_contour_area_px: float = 80.0
    use_kalman: bool = True
    kalman_process_noise: float = 1e-2
    kalman_measurement_noise: float = 1e-1


# --------------------------------------------------------------------------- #
# Motion generation
# --------------------------------------------------------------------------- #
@dataclass
class MotionConfig:
    """Parameters of the predefined motion patterns executed by Robot A.

    The pattern is drawn in a *vertical* plane (the reference plane of Figure 1),
    with an additional sinusoidal oscillation perpendicular to that plane.
    """

    pattern: MotionPattern = MotionPattern.LISSAJOUS
    # Centre of the pattern (world frame) = the synchronization point. Placed in
    # front of Robot A, within its ~0.85 m reach (base at z=0.7) and inside the
    # camera's view from Robot B.
    center: Tuple[float, float, float] = (0.55, 0.0, 1.0)
    # In-plane amplitudes (m).
    amplitude_x: float = 0.15   # horizontal in-plane (world Y here, see plane def)
    amplitude_z: float = 0.15   # vertical in-plane (world Z)
    # Perpendicular (out-of-plane) sinusoid amplitude (m).
    amplitude_perp: float = 0.05
    # Angular frequencies (rad/s).
    omega: float = 0.6
    omega_perp: float = 0.9
    # Lissajous specific: x = A*sin(a t + delta), y = B*sin(b t).
    lissajous_a: float = 1.0
    lissajous_b: float = 2.0
    lissajous_delta: float = 1.5707963   # pi/2
    # Spiral/helix specific.
    spiral_growth: float = 0.02          # m per rad
    helix_pitch: float = 0.03            # m per rad along perpendicular axis
    # Duration of one motion-pattern episode (s).
    pattern_duration_s: float = 20.0
    # The plane normal (unit) defines "perpendicular"; default plane is x=const
    # (i.e. the vertical Y-Z plane between the robots).
    plane_normal: Tuple[float, float, float] = (1.0, 0.0, 0.0)


# --------------------------------------------------------------------------- #
# Control
# --------------------------------------------------------------------------- #
@dataclass
class ControlConfig:
    """Gains for Robot B's visual servoing / joint control."""

    # Image-Based Visual Servoing.
    ibvs_lambda: float = 2.0            # servo gain (tuned: low peak tracking error)
    ibvs_desired_feature_scale: float = 1.0
    # Desired object apparent size (fraction of image height) => controls standoff.
    # 0.07 corresponds to a safe ~0.8 m standoff for the 5 cm object (see camera model).
    desired_object_height_frac: float = 0.07
    # Desired object centroid in normalized image coords (0,0 = image centre).
    desired_centroid: Tuple[float, float] = (0.0, 0.0)
    # Depth-estimate clamp (m) to keep the interaction matrix well-conditioned.
    min_depth: float = 0.2
    max_depth: float = 3.0
    # Damped-least-squares IK.
    dls_damping: float = 0.08
    # Null-space secondary-task gain (joint-limit avoidance for Panda).
    nullspace_gain: float = 1.0
    # Joint velocity command saturation (fraction of max_joint_velocity).
    velocity_saturation_frac: float = 0.4
    # Robot A joint controller P-gain for setpoint tracking (when not using sim IK).
    robot_a_kp: float = 5.0
    # Online (CoppeliaSim native-IK) visual-aiming gains for Robot B. These map the
    # image-feature error to incremental camera pose changes each step; flip a sign
    # if the Panda turns the wrong way in your setup.
    online_aim_yaw_gain: float = 0.6      # response to horizontal centroid error
    online_aim_pitch_gain: float = 0.6    # response to vertical centroid error
    online_approach_gain: float = 0.4     # response to apparent-size (standoff) error
    online_step_limit: float = 0.05       # max per-step increment (rad / m)


# --------------------------------------------------------------------------- #
# Trajectory & optimization
# --------------------------------------------------------------------------- #
@dataclass
class TrajectoryConfig:
    """Point-to-point trajectory generation parameters (Robot A pick/place)."""

    profile: str = "quintic"          # "quintic" | "trapezoidal" | "cubic"
    default_duration_s: float = 3.0
    sample_dt: float = 0.02
    # Trapezoidal profile: fraction of duration spent accelerating.
    accel_fraction: float = 0.25


@dataclass
class OptimizationConfig:
    """Time-optimal / energy / jerk optimization parameters."""

    objective: str = "time"           # "time" | "energy" | "jerk"
    n_samples: int = 200
    # Safety fraction applied to velocity/acceleration limits during optimization.
    velocity_limit_frac: float = 0.9
    acceleration_limit_frac: float = 0.9
    # Energy model: E = sum(tau_i^2 * dt); torque approximated by inertia*accel.
    joint_inertia: float = 1.0


# --------------------------------------------------------------------------- #
# Simulation
# --------------------------------------------------------------------------- #
@dataclass
class SimulationConfig:
    """Top-level simulation loop parameters."""

    timestep_s: float = 0.05          # stepped-mode dt
    max_duration_s: float = 60.0
    use_stepping: bool = True
    render: bool = True


# --------------------------------------------------------------------------- #
# Logging
# --------------------------------------------------------------------------- #
@dataclass
class LoggingConfig:
    """Where and how run data is persisted."""

    log_dir: str = "logs"
    csv_filename: str = "run_log.csv"
    json_filename: str = "run_summary.json"
    level: str = "INFO"
    flush_every: int = 20


# --------------------------------------------------------------------------- #
# Robustness / fault injection (for tests)
# --------------------------------------------------------------------------- #
@dataclass
class RobustnessConfig:
    """Knobs used by the robustness / failure test-suite to perturb the system."""

    camera_latency_frames: int = 0
    frame_drop_probability: float = 0.0
    image_gaussian_noise_std: float = 0.0    # 0..255 scale
    motion_blur_kernel: int = 0
    lighting_gain: float = 1.0               # multiplicative brightness
    occlusion_fraction: float = 0.0          # fraction of bbox occluded
    inject_object_disappear_at_s: float = -1.0   # <0 disables


# --------------------------------------------------------------------------- #
# Aggregate
# --------------------------------------------------------------------------- #
@dataclass
class Config:
    """Aggregate configuration object consumed across the whole project."""

    connection: ConnectionConfig = field(default_factory=ConnectionConfig)
    ur5: UR5Config = field(default_factory=UR5Config)
    panda: PandaConfig = field(default_factory=PandaConfig)
    gripper: GripperConfig = field(default_factory=GripperConfig)
    obj: ObjectConfig = field(default_factory=ObjectConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    vision: VisionConfig = field(default_factory=VisionConfig)
    motion: MotionConfig = field(default_factory=MotionConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    trajectory: TrajectoryConfig = field(default_factory=TrajectoryConfig)
    optimization: OptimizationConfig = field(default_factory=OptimizationConfig)
    simulation: SimulationConfig = field(default_factory=SimulationConfig)
    logging: LoggingConfig = field(default_factory=LoggingConfig)
    robustness: RobustnessConfig = field(default_factory=RobustnessConfig)


# The global, importable configuration instance.
CONFIG = Config()
