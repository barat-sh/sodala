"""Kinematics tests: FK/IK round-trips, Jacobian validation, redundancy, limits."""

import numpy as np
import pytest

from kinematics.jacobian import geometric_jacobian, numerical_jacobian
from kinematics.ur5_kin import UR5Kinematics
from kinematics.panda_kin import PandaKinematics
from utilities.transforms import pose_error


def _sample_within_limits(robot, rng, margin=0.15):
    """Sample a configuration strictly inside the robot's joint limits.

    Essential for the Panda, whose joint-4 range is entirely negative
    (-3.07..-0.07): naive symmetric sampling would produce *infeasible* targets
    that a limit-respecting solver rightly cannot reach.
    """
    lo = np.asarray(robot.joint_lower) + margin
    hi = np.asarray(robot.joint_upper) - margin
    return rng.uniform(lo, hi)


@pytest.fixture(scope="module")
def ur5():
    return UR5Kinematics()


@pytest.fixture(scope="module")
def panda():
    return PandaKinematics()


def test_ur5_analytic_vs_numerical_jacobian(ur5):
    rng = np.random.default_rng(0)
    for _ in range(10):
        q = rng.uniform(-1.5, 1.5, size=6)
        J = geometric_jacobian(ur5.robot, q)
        Jn = numerical_jacobian(ur5.robot, q)
        assert np.allclose(J, Jn, atol=1e-4), "UR5 Jacobian mismatch"


def test_panda_analytic_vs_numerical_jacobian(panda):
    rng = np.random.default_rng(1)
    for _ in range(10):
        q = rng.uniform(-1.0, 1.0, size=7)
        J = geometric_jacobian(panda.robot, q)
        Jn = numerical_jacobian(panda.robot, q)
        assert np.allclose(J, Jn, atol=1e-4), "Panda Jacobian mismatch"


def test_ur5_fk_ik_roundtrip(ur5):
    rng = np.random.default_rng(2)
    successes = 0
    for _ in range(20):
        q_true = rng.uniform(-1.2, 1.2, size=6)
        T = ur5.fk(q_true)
        res = ur5.ik(T, q_seed=q_true + rng.normal(0, 0.1, size=6))
        if res.success:
            successes += 1
            assert np.linalg.norm(pose_error(ur5.fk(res.q), T)) < 1e-3
    assert successes >= 18, f"UR5 IK converged only {successes}/20 times"


def test_panda_fk_ik_roundtrip_redundant(panda):
    rng = np.random.default_rng(3)
    successes = 0
    for _ in range(20):
        q_true = _sample_within_limits(panda.robot, rng)
        T = panda.fk(q_true)
        res = panda.ik(T, q_seed=q_true + rng.normal(0, 0.08, size=7))
        if res.success:
            successes += 1
            assert np.linalg.norm(pose_error(panda.fk(res.q), T)) < 1e-3
    # Redundant DLS on feasible targets should converge nearly always; allow a
    # small margin for the occasional near-singular sample.
    assert successes >= 18, f"Panda IK converged only {successes}/20 times"


def test_panda_respects_joint_limits(panda):
    rng = np.random.default_rng(4)
    q_true = _sample_within_limits(panda.robot, rng)
    T = panda.fk(q_true)
    res = panda.ik(T, q_seed=panda.robot.clamp(np.zeros(7)))
    assert panda.robot.within_limits(res.q, tol=1e-6)


def test_nullspace_does_not_disturb_task(panda):
    """A null-space joint velocity must not move the end-effector."""
    q = np.array([0.1, -0.3, 0.2, -1.8, 0.1, 1.4, 0.5])
    J = panda.jacobian(q)
    dq = panda.resolved_rate(q, np.zeros(6))   # zero task velocity => pure null-space
    ee_vel = J @ dq
    assert np.linalg.norm(ee_vel) < 1e-6, "null-space motion leaked into the task"
