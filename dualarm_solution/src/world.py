"""Builds the simulation world: two tables, UR5 (Robot A, suction gripper),
Franka Panda (Robot B, wrist camera), red target cube, visual-only occluder."""
import os
import numpy as np
import pybullet as p
import pybullet_data
import config as C
from ur5_model import write_ur5_urdf

HERE = os.path.dirname(os.path.abspath(__file__))


def make_table(center, half=(0.30, 0.35), h=C.TABLE_H):
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[half[0], half[1], h / 2])
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[half[0], half[1], h / 2],
                              rgbaColor=[0.92, 0.92, 0.94, 1])
    return p.createMultiBody(0, col, vis, [center[0], center[1], h / 2])


def build_world():
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.setTimeStep(C.DT)
    p.loadURDF("plane.urdf")

    make_table((C.A_BASE[0], 0))
    make_table((C.B_BASE[0], 0))

    urdf = os.path.join(HERE, "ur5_generated.urdf")
    write_ur5_urdf(urdf)
    robA = p.loadURDF(urdf, C.A_BASE, p.getQuaternionFromEuler([0, 0, 0]),
                      useFixedBase=True)

    robB = p.loadURDF("franka_panda/panda.urdf", C.B_BASE,
                      p.getQuaternionFromEuler([0, 0, np.pi]),
                      useFixedBase=True)

    # red cube (object to grasp)
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[C.CUBE_HALF] * 3)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[C.CUBE_HALF] * 3,
                              rgbaColor=[0.92, 0.08, 0.08, 1])
    cube = p.createMultiBody(0.08, col, vis, C.CUBE_START)
    p.changeDynamics(cube, -1, lateralFriction=0.9)

    # visual-only occluder panel (no collision shape) parked below floor
    occ_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.01, 0.20, 0.18],
                                  rgbaColor=[0.45, 0.45, 0.48, 1])
    occluder = p.createMultiBody(0, -1, occ_vis, [0.22, 0.0, -1.0])

    # joint maps
    def revolute_joints(rob):
        return [j for j in range(p.getNumJoints(rob))
                if p.getJointInfo(rob, j)[2] == p.JOINT_REVOLUTE]

    a_joints = revolute_joints(robA)
    names = {p.getJointInfo(robA, j)[12].decode(): j
             for j in range(p.getNumJoints(robA))}
    a_ee = names["tool0"]
    a_tip = names["suction_link"]

    b_names = {p.getJointInfo(robB, j)[12].decode(): j
               for j in range(p.getNumJoints(robB))}
    b_arm = [b_names[f"panda_link{i}"] for i in range(1, 8)]
    b_hand = b_names["panda_hand"]

    return dict(robA=robA, robB=robB, cube=cube, occluder=occluder,
                a_joints=a_joints, a_ee=a_ee, a_tip=a_tip,
                b_arm=b_arm, b_hand=b_hand)


def set_arm(rob, joints, q):
    for j, v in zip(joints, q):
        p.resetJointState(rob, j, v)


def position_control(rob, joints, q, force=250, gain=0.15):
    p.setJointMotorControlArray(rob, joints, p.POSITION_CONTROL,
                                targetPositions=list(q),
                                forces=[force] * len(joints),
                                positionGains=[gain] * len(joints))


def ik_a(rob, ee_link, pos, orn, seed=None, joints=None):
    if seed is not None and joints is not None:
        for j, v in zip(joints, seed):
            p.resetJointState(rob, j, v)
    q = p.calculateInverseKinematics(rob, ee_link, list(pos), list(orn),
                                     maxNumIterations=200,
                                     residualThreshold=1e-5)
    return np.array(q[:6])
