"""Tests for trajectory generation, motion patterns and optimization."""

import numpy as np
import pytest

from config import CONFIG, MotionConfig, MotionPattern, TrajectoryConfig
from planning.interpolators import cubic, quintic, trapezoidal
from planning.trajectory import JointTrajectory
from planning.motion_patterns import MotionPatternGenerator
from optimization.time_optimal import TimeOptimalPlanner
from optimization.min_jerk import MinimumJerkPlanner
from optimization.compare import compare_point_to_point


# --------------------------------------------------------------------------- #
# Interpolators
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("profile", [quintic, cubic,
                                     lambda t, T: trapezoidal(t, T, 0.25)])
def test_profile_boundary_conditions(profile):
    T = 2.0
    s0, sd0, _ = profile(0.0, T)
    s1, sd1, _ = profile(T, T)
    assert abs(s0 - 0.0) < 1e-9 and abs(s1 - 1.0) < 1e-6
    assert abs(sd0) < 1e-9 and abs(sd1) < 1e-6   # rest-to-rest


def test_quintic_zero_endpoint_acceleration():
    T = 3.0
    _, _, sdd0 = quintic(0.0, T)
    _, _, sdd1 = quintic(T, T)
    assert abs(sdd0) < 1e-9 and abs(sdd1) < 1e-9


def test_trapezoidal_travels_unit_distance():
    T = 5.0
    s_end, _, _ = trapezoidal(T, T, 0.3)
    assert abs(s_end - 1.0) < 1e-6


# --------------------------------------------------------------------------- #
# Trajectory
# --------------------------------------------------------------------------- #
def test_joint_trajectory_endpoints():
    q0 = np.array([0.0, 0.0, 0.0])
    q1 = np.array([1.0, -2.0, 0.5])
    traj = JointTrajectory().generate(q0, q1, duration=2.0)
    assert np.allclose(traj.q[0], q0, atol=1e-6)
    assert np.allclose(traj.q[-1], q1, atol=1e-5)
    assert np.allclose(traj.qd[0], 0.0, atol=1e-6)
    assert np.allclose(traj.qd[-1], 0.0, atol=1e-5)


# --------------------------------------------------------------------------- #
# Motion patterns
# --------------------------------------------------------------------------- #
def test_circle_stays_on_radius():
    cfg = MotionConfig(pattern=MotionPattern.CIRCLE, amplitude_x=0.1, amplitude_perp=0.0)
    gen = MotionPatternGenerator(cfg)
    center = np.asarray(cfg.center)
    for t in np.linspace(0, 10, 50):
        r = np.linalg.norm(gen.position(t) - center)
        assert abs(r - 0.1) < 1e-6


def test_pattern_velocity_matches_finite_difference():
    cfg = MotionConfig(pattern=MotionPattern.LISSAJOUS)
    gen = MotionPatternGenerator(cfg)
    eps = 1e-6
    for t in np.linspace(0.5, 8, 20):
        fd = (gen.position(t + eps) - gen.position(t - eps)) / (2 * eps)
        assert np.allclose(gen.velocity(t), fd, atol=1e-4)


def test_pattern_lies_in_plane():
    """In-plane pattern (zero perpendicular amplitude) stays on the plane."""
    cfg = MotionConfig(pattern=MotionPattern.ELLIPSE, amplitude_perp=0.0,
                       plane_normal=(1.0, 0.0, 0.0))
    gen = MotionPatternGenerator(cfg)
    for t in np.linspace(0, 10, 40):
        # plane normal is world-x => x coordinate stays at center x.
        assert abs(gen.position(t)[0] - cfg.center[0]) < 1e-9


# --------------------------------------------------------------------------- #
# Optimization
# --------------------------------------------------------------------------- #
def test_time_optimal_respects_limits():
    v_max = np.array([2.0, 2.0, 2.0])
    a_max = np.array([5.0, 5.0, 5.0])
    q0 = np.zeros(3)
    q1 = np.array([1.5, -1.0, 0.8])
    traj, T = TimeOptimalPlanner(v_max, a_max).plan(q0, q1)
    frac_v = CONFIG.optimization.velocity_limit_frac
    frac_a = CONFIG.optimization.acceleration_limit_frac
    assert np.max(np.abs(traj.qd)) <= v_max.max() * frac_v + 1e-3
    assert np.max(np.abs(traj.qdd)) <= a_max.max() * frac_a + 1e-2
    assert np.allclose(traj.q[-1], q1, atol=1e-3)


def test_time_optimal_faster_than_naive():
    v_max = np.array([2.0] * 6)
    a_max = np.array([8.0] * 6)
    q0 = np.zeros(6)
    q1 = np.array([1.0, -1.5, 1.2, -0.8, 0.6, -1.0])
    results = compare_point_to_point(q0, q1, v_max, a_max, naive_duration=3.0)
    assert results["time_optimal"]["duration_s"] < results["naive_cubic"]["duration_s"]


def test_min_jerk_smoother_than_time_optimal():
    """Min-jerk should have lower peak acceleration than the aggressive time-optimal."""
    v_max = np.array([2.0] * 3)
    a_max = np.array([8.0] * 3)
    q0 = np.zeros(3)
    q1 = np.array([1.0, 1.0, 1.0])
    mj = MinimumJerkPlanner().plan(q0, q1, duration=3.0)
    topt, _ = TimeOptimalPlanner(v_max, a_max).plan(q0, q1)
    assert np.max(np.abs(mj.qdd)) < np.max(np.abs(topt.qdd))
