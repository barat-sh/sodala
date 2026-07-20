"""Tests for the homogeneous-transform utilities."""

import numpy as np

from utilities.transforms import (homogeneous, invert_transform,
                                   matrix_to_axis_angle, matrix_to_rpy,
                                   pose_error, rpy_to_matrix, skew, transform_point)


def test_rpy_matrix_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(20):
        rpy = rng.uniform(-1.0, 1.0, size=3)
        R = rpy_to_matrix(*rpy)
        assert np.allclose(matrix_to_rpy(R), rpy, atol=1e-6)
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-9)   # orthonormal


def test_invert_transform_is_inverse():
    rng = np.random.default_rng(1)
    R = rpy_to_matrix(*rng.uniform(-1, 1, 3))
    T = homogeneous(R, rng.uniform(-1, 1, 3))
    assert np.allclose(invert_transform(T) @ T, np.eye(4), atol=1e-9)


def test_skew_is_cross_product():
    a = np.array([0.2, -0.5, 0.7])
    b = np.array([1.0, 2.0, -1.0])
    assert np.allclose(skew(a) @ b, np.cross(a, b))


def test_axis_angle_zero_for_identity():
    assert np.allclose(matrix_to_axis_angle(np.eye(3)), np.zeros(3))


def test_pose_error_zero_when_equal():
    R = rpy_to_matrix(0.3, -0.2, 0.5)
    T = homogeneous(R, [0.1, 0.2, 0.3])
    assert np.allclose(pose_error(T, T), np.zeros(6), atol=1e-9)


def test_transform_point():
    T = homogeneous(rpy_to_matrix(0, 0, np.pi / 2), [1.0, 0.0, 0.0])
    p = transform_point(T, [1.0, 0.0, 0.0])
    assert np.allclose(p, [1.0, 1.0, 0.0], atol=1e-9)
