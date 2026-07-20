"""Robot B (7-DoF Franka) joint-space visual servo controller.

PBVS control law (camera frame): the object should sit at m* = [0,0,d]^T in
the camera frame with the optical axis pointing at it.
  e_p = m_hat_cam - m*                        (position error, camera frame)
  e_o = z_axis x dir_to_object                (gaze alignment error)
  xi_cam = [Kp_pos * e_p ; Kp_ori * e_o]      (commanded camera twist)
Twist is mapped to the world frame and to joint velocities with damped
least-squares inverse of the geometric Jacobian; kinematic redundancy
(7 DoF vs 6-DoF task) is resolved by projecting a joint-centering gradient
into the Jacobian null space:
  dq = J_dls^+ xi + (I - J^+ J) * k * (q_mid - q)
Velocities are clamped to joint velocity limits.
"""
import numpy as np
import pybullet as p
import config as C


class PandaServo:
    def __init__(self, rob, arm_joints, hand_link):
        self.rob = rob
        self.arm = arm_joints          # 7 movable arm joint indices
        self.hand = hand_link
        infos = [p.getJointInfo(rob, j) for j in arm_joints]
        self.q_lo = np.array([i[8] for i in infos])
        self.q_hi = np.array([i[9] for i in infos])
        self.q_mid = C.PANDA_MID.copy()   # null-space attractor: nominal pose
        self.n_movable = len(self._movable_joints())
        # pybullet's calculateJacobian is expressed in the robot BASE frame
        _, bq = p.getBasePositionAndOrientation(rob)
        self.Rb = np.array(p.getMatrixFromQuaternion(bq)).reshape(3, 3)

    def _movable_joints(self):
        mv = []
        for j in range(p.getNumJoints(self.rob)):
            if p.getJointInfo(self.rob, j)[2] != p.JOINT_FIXED:
                mv.append(j)
        return mv

    def q(self):
        return np.array([p.getJointState(self.rob, j)[0] for j in self.arm])

    def dq_measured(self):
        return np.array([p.getJointState(self.rob, j)[1] for j in self.arm])

    def jacobian(self):
        mv = self._movable_joints()
        qs = [p.getJointState(self.rob, j)[0] for j in mv]
        zeros = [0.0] * len(mv)
        Jlin, Jang = p.calculateJacobian(self.rob, self.hand, [0, 0, 0],
                                         qs, zeros, zeros)
        J = np.vstack([np.array(Jlin), np.array(Jang)])
        cols = [mv.index(j) for j in self.arm]
        return J[:, cols]

    def command(self, obj_world, eye, R_wc, v_obj=None):
        """One servo tick. obj_world: filtered object position estimate;
        v_obj: estimated object velocity (world) used as feed-forward so the
        camera moves with the target instead of lagging it."""
        # errors in camera frame
        m_cam = R_wc.T @ (obj_world - eye)
        e_p = m_cam - np.array([0.0, 0.0, C.CAM_STANDOFF])
        d = np.linalg.norm(m_cam)
        e_o_cam = np.zeros(3)
        if d > 1e-6:
            dir_cam = m_cam / d
            e_o_cam = np.cross(np.array([0.0, 0.0, 1.0]), dir_cam)
        v_cam = C.KP_POS * e_p
        w_cam = C.KP_ORI * e_o_cam
        # map camera twist to world, add velocity feed-forward
        v_w = R_wc @ v_cam
        if v_obj is not None:
            v_w = v_w + v_obj
        w_w = R_wc @ w_cam
        # camera is offset r from hand: v_hand = v_cam_point - w x r
        st = p.getLinkState(self.rob, self.hand, computeForwardKinematics=True)
        Rh = np.array(p.getMatrixFromQuaternion(st[5])).reshape(3, 3)
        r = Rh @ np.array([0.09, 0.0, 0.0])   # camera mount offset
        v_hand = v_w - np.cross(w_w, r)
        # express twist in base frame (pybullet Jacobian convention)
        xi = np.hstack([self.Rb.T @ v_hand, self.Rb.T @ w_w])

        J = self.jacobian()
        JJt = J @ J.T + (C.DLS_LAMBDA ** 2) * np.eye(6)
        J_dls = J.T @ np.linalg.solve(JJt, np.eye(6))
        q = self.q()
        dq_task = J_dls @ xi
        # null-space joint centering (redundancy resolution)
        N = np.eye(7) - J_dls @ J
        dq_null = N @ (C.NULLSPACE_K * (self.q_mid - q))
        dq = dq_task + dq_null
        m = np.max(np.abs(dq))
        if m > C.B_VMAX:
            dq *= C.B_VMAX / m
        # joint-limit guard: zero velocities pushing past limits
        margin = 0.03
        for i in range(7):
            if q[i] > self.q_hi[i] - margin and dq[i] > 0:
                dq[i] = 0.0
            if q[i] < self.q_lo[i] + margin and dq[i] < 0:
                dq[i] = 0.0
        p.setJointMotorControlArray(self.rob, self.arm, p.VELOCITY_CONTROL,
                                    targetVelocities=dq.tolist(),
                                    forces=[87.0] * 7)
        return e_p, dq
