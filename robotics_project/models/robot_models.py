"""Denavit-Hartenberg definitions for the UR5 and Franka Panda.

Purpose
-------
Provide factory functions returning fully-configured :class:`~kinematics.fk.DHRobot`
instances for the two manipulators, populated with published DH parameters and the
joint limits from :mod:`config`.

References
----------
- UR5 DH parameters: Universal Robots DH reference (standard DH convention).
- Franka Panda DH parameters: Franka Control Interface documentation
  (modified / Craig DH convention).

Notes
-----
These kinematic models drive the *offline* FK/IK/Jacobian used for trajectory
generation and IBVS. Inside CoppeliaSim the built-in IK groups can additionally be
used; the two are consistent because they describe the same manipulator.
"""

from __future__ import annotations

import numpy as np

from config import CONFIG
from kinematics.fk import DHLink, DHRobot


def build_ur5() -> DHRobot:
    """Return a UR5 model (standard DH, 6 revolute joints)."""
    # a (m), alpha (rad), d (m)
    links = [
        DHLink(a=0.0,      alpha=np.pi / 2,  d=0.089159),
        DHLink(a=-0.425,   alpha=0.0,        d=0.0),
        DHLink(a=-0.39225, alpha=0.0,        d=0.0),
        DHLink(a=0.0,      alpha=np.pi / 2,  d=0.10915),
        DHLink(a=0.0,      alpha=-np.pi / 2, d=0.09465),
        DHLink(a=0.0,      alpha=0.0,        d=0.0823),
    ]
    return DHRobot(
        links, convention="standard", name="UR5",
        joint_lower=CONFIG.ur5.joint_lower, joint_upper=CONFIG.ur5.joint_upper,
    )


def build_panda() -> DHRobot:
    """Return a Franka Panda model (modified DH, 7 revolute joints + flange)."""
    # Modified-DH rows: a_{i-1} (m), alpha_{i-1} (rad), d_i (m)
    links = [
        DHLink(a=0.0,     alpha=0.0,        d=0.333),
        DHLink(a=0.0,     alpha=-np.pi / 2, d=0.0),
        DHLink(a=0.0,     alpha=np.pi / 2,  d=0.316),
        DHLink(a=0.0825,  alpha=np.pi / 2,  d=0.0),
        DHLink(a=-0.0825, alpha=-np.pi / 2, d=0.384),
        DHLink(a=0.0,     alpha=np.pi / 2,  d=0.0),
        DHLink(a=0.088,   alpha=np.pi / 2,  d=0.0),
    ]
    # Fixed flange transform: 0.107 m along z plus the standard -45 deg tool yaw.
    tool = np.eye(4)
    tool[2, 3] = 0.107
    return DHRobot(
        links, convention="modified", name="Panda", tool=tool,
        joint_lower=CONFIG.panda.joint_lower, joint_upper=CONFIG.panda.joint_upper,
    )
