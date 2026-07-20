"""Homogeneous-transform and rotation utilities.

Purpose
-------
Small, dependency-light (numpy only) helpers for the rigid-body transforms used
throughout kinematics, camera modelling and visual servoing.

Contents
--------
- Rotation matrices about principal axes and from roll-pitch-yaw.
- Homogeneous transform construction / inversion / composition.
- Conversions between rotation matrices and axis-angle / quaternion.
- Skew-symmetric operator.

Conventions
-----------
- Transforms are 4x4 numpy arrays mapping points expressed in the child frame to
  the parent frame: ``p_parent = T_parent_child @ p_child`` (points in homogeneous
  coordinates).
- RPY uses the Z-Y-X intrinsic convention (yaw, pitch, roll), matching CoppeliaSim's
  ``sim.setObjectOrientation`` Euler angles when applied as (alpha, beta, gamma).
"""

from __future__ import annotations

import numpy as np


def skew(v: np.ndarray) -> np.ndarray:
    """Return the 3x3 skew-symmetric matrix of a 3-vector (so skew(a)@b = a x b)."""
    v = np.asarray(v, dtype=float).ravel()
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def rot_x(a: float) -> np.ndarray:
    """Rotation about X by angle ``a`` (rad)."""
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a: float) -> np.ndarray:
    """Rotation about Y by angle ``a`` (rad)."""
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a: float) -> np.ndarray:
    """Rotation about Z by angle ``a`` (rad)."""
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Convert roll-pitch-yaw (rad) to a 3x3 rotation matrix (R = Rz Ry Rx)."""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def matrix_to_rpy(R: np.ndarray) -> np.ndarray:
    """Extract roll-pitch-yaw (rad) from a 3x3 rotation matrix (Z-Y-X)."""
    R = np.asarray(R, dtype=float)
    pitch = np.arctan2(-R[2, 0], np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2))
    if np.isclose(np.cos(pitch), 0.0):
        # Gimbal lock; set roll = 0 and solve yaw.
        yaw = np.arctan2(-R[0, 1], R[1, 1])
        roll = 0.0
    else:
        yaw = np.arctan2(R[1, 0], R[0, 0])
        roll = np.arctan2(R[2, 1], R[2, 2])
    return np.array([roll, pitch, yaw])


def homogeneous(R: np.ndarray, p: np.ndarray) -> np.ndarray:
    """Assemble a 4x4 homogeneous transform from rotation ``R`` and translation ``p``."""
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=float)
    T[:3, 3] = np.asarray(p, dtype=float).ravel()
    return T


def make_transform(position, rpy) -> np.ndarray:
    """Homogeneous transform from a position (3,) and an RPY triple (3,)."""
    return homogeneous(rpy_to_matrix(*rpy), np.asarray(position, dtype=float))


def invert_transform(T: np.ndarray) -> np.ndarray:
    """Invert a 4x4 homogeneous transform efficiently (transpose of R, no full inv)."""
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    p = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ p
    return Ti


def transform_point(T: np.ndarray, p: np.ndarray) -> np.ndarray:
    """Apply a 4x4 transform to a 3-vector point."""
    p = np.asarray(p, dtype=float).ravel()
    return (T @ np.append(p, 1.0))[:3]


def matrix_to_axis_angle(R: np.ndarray) -> np.ndarray:
    """Return a rotation vector (axis * angle) from a 3x3 rotation matrix.

    Used to express orientation error as a 3-vector for the pose task in DLS IK.
    """
    R = np.asarray(R, dtype=float)
    angle = np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    if np.isclose(angle, 0.0):
        return np.zeros(3)
    if np.isclose(angle, np.pi):
        # Numerically-stable branch for angle ~ pi.
        A = (R + np.eye(3)) / 2.0
        axis = np.sqrt(np.clip(np.diag(A), 0.0, None))
        # Fix signs using off-diagonal terms.
        if axis[0] > 1e-6:
            axis[1] = np.sign(A[0, 1]) * axis[1]
            axis[2] = np.sign(A[0, 2]) * axis[2]
        return axis * angle
    axis = np.array([R[2, 1] - R[1, 2],
                     R[0, 2] - R[2, 0],
                     R[1, 0] - R[0, 1]]) / (2.0 * np.sin(angle))
    return axis * angle


def matrix_to_quaternion(R: np.ndarray) -> np.ndarray:
    """Convert a 3x3 rotation matrix to a quaternion ``[qx, qy, qz, qw]``
    (CoppeliaSim's pose convention)."""
    R = np.asarray(R, dtype=float)
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    return np.array([qx, qy, qz, qw])


def quaternion_to_matrix(q) -> np.ndarray:
    """Convert a quaternion ``[qx, qy, qz, qw]`` to a 3x3 rotation matrix."""
    x, y, z, w = np.asarray(q, dtype=float)
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def pose7(position, rpy) -> list:
    """Return a CoppeliaSim pose ``[x,y,z,qx,qy,qz,qw]`` from position + RPY."""
    q = matrix_to_quaternion(rpy_to_matrix(*rpy))
    p = np.asarray(position, dtype=float)
    return [float(p[0]), float(p[1]), float(p[2]),
            float(q[0]), float(q[1]), float(q[2]), float(q[3])]


def pose_error(T_current: np.ndarray, T_desired: np.ndarray) -> np.ndarray:
    """6-vector spatial error [translation(3); rotation(3)] from current to desired.

    The rotation part is the axis-angle of ``R_current^T R_desired`` expressed in
    the current frame, suitable as the error input to a resolved-rate / DLS loop.
    """
    T_current = np.asarray(T_current, dtype=float)
    T_desired = np.asarray(T_desired, dtype=float)
    dp = T_desired[:3, 3] - T_current[:3, 3]
    R_err = T_current[:3, :3].T @ T_desired[:3, :3]
    do = T_current[:3, :3] @ matrix_to_axis_angle(R_err)
    return np.concatenate([dp, do])
