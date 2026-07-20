"""Perception for Robot B: eye-in-hand RGB-D camera, red-object detection,
back-projection to 3D, constant-velocity Kalman filter (latency compensation
and occlusion coasting)."""
import numpy as np
import pybullet as p
import cv2
import config as C


# Fixed camera mount rotation (hand frame -> CV camera frame: z fwd, x right,
# y down). Chosen so that at the nominal arm pose the optical axis is
# horizontal, pointing at Robot A's workspace.
R_MOUNT = np.array([[-4.22544064e-04, 9.67349425e-01, 2.53446073e-01],
                    [9.99999906e-01, 3.83584196e-04, 2.03136202e-04],
                    [9.92857802e-05, 2.53446135e-01, -9.67349496e-01]])

CAM_OFFSET_HAND = np.array([0.09, 0.0, 0.0])   # camera slung under the palm


def camera_pose_from_hand(robB, hand_link):
    """Eye-in-hand camera: rigid mount on the Franka hand (6 cm offset along
    hand z), fixed angled rotation R_MOUNT."""
    st = p.getLinkState(robB, hand_link, computeForwardKinematics=True)
    pos = np.array(st[4])
    R = np.array(p.getMatrixFromQuaternion(st[5])).reshape(3, 3)
    R_wc = R @ R_MOUNT
    eye = pos + R @ CAM_OFFSET_HAND
    return eye, R_wc


def intrinsics():
    fy = C.CAM_H / (2.0 * np.tan(np.radians(C.CAM_FOV) / 2.0))
    fx = fy
    cx, cy = C.CAM_W / 2.0, C.CAM_H / 2.0
    return fx, fy, cx, cy


def render(eye, R_wc):
    target = eye + R_wc[:, 2]
    up = -R_wc[:, 1]
    V = p.computeViewMatrix(eye.tolist(), target.tolist(), up.tolist())
    P = p.computeProjectionMatrixFOV(C.CAM_FOV, C.CAM_W / C.CAM_H,
                                     C.CAM_NEAR, C.CAM_FAR)
    w, h, rgb, depth, _ = p.getCameraImage(
        C.CAM_W, C.CAM_H, V, P, renderer=p.ER_TINY_RENDERER,
        flags=p.ER_NO_SEGMENTATION_MASK)
    rgb = np.reshape(rgb, (h, w, 4))[:, :, :3].astype(np.uint8)
    depth = np.reshape(depth, (h, w))
    return rgb, depth


def depth_to_metric(d):
    return C.CAM_FAR * C.CAM_NEAR / (C.CAM_FAR - (C.CAM_FAR - C.CAM_NEAR) * d)


def detect_red(rgb, depth):
    """Returns (found, uv, Z, area). Z = metric depth along optical axis."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    m1 = cv2.inRange(hsv, (0, 90, 60), (10, 255, 255))
    m2 = cv2.inRange(hsv, (170, 90, 60), (180, 255, 255))
    mask = cv2.morphologyEx(m1 | m2, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return False, None, None, 0
    c = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(c)
    if area < 12:
        return False, None, None, area
    M = cv2.moments(c)
    u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
    hull = np.zeros(mask.shape, np.uint8)
    cv2.drawContours(hull, [c], -1, 255, -1)
    zs = depth[hull > 0]
    Z = depth_to_metric(np.median(zs))
    return True, (u, v), Z, area


def backproject(uv, Z, eye, R_wc):
    fx, fy, cx, cy = intrinsics()
    X = (uv[0] - cx) * Z / fx
    Y = (uv[1] - cy) * Z / fy
    return eye + R_wc @ np.array([X, Y, Z])


class KalmanCV:
    """Constant-velocity Kalman filter on 3D object position."""

    def __init__(self, dt, q=8.0, r=4e-4):
        self.dt = dt
        self.x = None                      # [px py pz vx vy vz]
        self.P = np.eye(6)
        self.F = np.eye(6)
        self.F[:3, 3:] = np.eye(3) * dt
        G = np.vstack([np.eye(3) * dt**2 / 2, np.eye(3) * dt])
        self.Q = q * G @ G.T
        self.R = np.eye(3) * r
        self.H = np.hstack([np.eye(3), np.zeros((3, 3))])
        self.miss = 0

    def step(self, z):
        if self.x is None:
            if z is None:
                return None
            self.x = np.hstack([z, np.zeros(3)])
            self.P = np.eye(6) * 0.05
            return self.x.copy()
        # predict
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        if z is not None:
            y = z - self.H @ self.x
            S = self.H @ self.P @ self.H.T + self.R
            K = self.P @ self.H.T @ np.linalg.inv(S)
            self.x = self.x + K @ y
            self.P = (np.eye(6) - K @ self.H) @ self.P
            self.miss = 0
        else:
            self.miss += 1
            if self.miss > 6:
                # long dropout: stop coasting, hold last position and let
                # uncertainty grow until the object is re-acquired
                self.x[3:] = 0.0
                self.P[:3, :3] += np.eye(3) * 5e-4
        return self.x.copy()

    def predict_ahead(self, t_ahead):
        if self.x is None:
            return None
        return self.x[:3] + self.x[3:] * t_ahead
