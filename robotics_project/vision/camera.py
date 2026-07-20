"""Pin-hole camera model: intrinsics, extrinsics and projection.

Purpose
-------
Encapsulate the perspective-projection model of Robot B's end-effector vision
sensor, converting between world/camera 3-D points, normalised image coordinates and
pixel coordinates. Also builds the intrinsic matrix ``K`` from the CoppeliaSim vision-
sensor parameters (resolution + horizontal field-of-view).

Camera model
------------
- **Intrinsics** ``K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]`` with
  ``fx = (W/2)/tan(FOV_h/2)``, ``fy = fx`` (square pixels), ``cx=W/2``, ``cy=H/2``.
- **Extrinsics** ``T_cw`` (world -> camera) is a 4x4 homogeneous transform (the
  inverse of the camera pose in the world).
- **Perspective projection**: a camera-frame point ``[X,Y,Z]`` maps to pixel
  ``u = fx X/Z + cx``, ``v = fy Y/Z + cy``.

Coordinate systems
------------------
- Camera frame: +Z forward (optical axis), +X right, +Y down (OpenCV convention).
- Pixel frame: origin top-left, u right, v down.
- Robot/world frame: metres, related to the camera by the extrinsic transform.

Notes
-----
Intrinsics from FOV assume no lens distortion (CoppeliaSim's ideal pin-hole sensor).
Real cameras would add distortion coefficients handled during calibration.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from config import CONFIG, CameraConfig


class CameraModel:
    """Ideal pin-hole camera derived from a CoppeliaSim vision sensor."""

    def __init__(self, cfg: Optional[CameraConfig] = None) -> None:
        self.cfg = cfg or CONFIG.camera
        self.width, self.height = self.cfg.resolution
        self.K = self._build_intrinsics()
        self.K_inv = np.linalg.inv(self.K)

    # ------------------------------------------------------------------ #
    def _build_intrinsics(self) -> np.ndarray:
        w, h = self.width, self.height
        fov_h = np.deg2rad(self.cfg.fov_horizontal_deg)
        fx = (w / 2.0) / np.tan(fov_h / 2.0)
        fy = fx                                  # square pixels
        cx, cy = w / 2.0, h / 2.0
        return np.array([[fx, 0.0, cx],
                         [0.0, fy, cy],
                         [0.0, 0.0, 1.0]])

    @property
    def fx(self) -> float:
        return float(self.K[0, 0])

    @property
    def fy(self) -> float:
        return float(self.K[1, 1])

    @property
    def cx(self) -> float:
        return float(self.K[0, 2])

    @property
    def cy(self) -> float:
        return float(self.K[1, 2])

    # ------------------------------------------------------------------ #
    def project(self, point_cam: np.ndarray) -> np.ndarray:
        """Project a 3-D camera-frame point to pixel coordinates ``(u, v)``."""
        X, Y, Z = np.asarray(point_cam, dtype=float).ravel()
        if Z <= 1e-9:
            raise ValueError("Point behind or on the camera plane (Z<=0)")
        u = self.fx * X / Z + self.cx
        v = self.fy * Y / Z + self.cy
        return np.array([u, v])

    def pixel_to_normalized(self, uv: np.ndarray) -> np.ndarray:
        """Convert pixel ``(u, v)`` to normalised image coordinates ``(x, y)``.

        Normalised coords are ``x = (u-cx)/fx``, ``y = (v-cy)/fy`` -- the ray
        direction used directly by the IBVS interaction matrix.
        """
        u, v = np.asarray(uv, dtype=float).ravel()
        return np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy])

    def backproject(self, uv: np.ndarray, depth: float) -> np.ndarray:
        """Recover the 3-D camera-frame point of pixel ``uv`` at a known ``depth``."""
        x, y = self.pixel_to_normalized(uv)
        return np.array([x * depth, y * depth, depth])

    def depth_from_apparent_size(self, apparent_px: float,
                                 true_size_m: float) -> float:
        """Estimate object depth from its apparent size (thin-lens similarity).

        ``Z = f * true_size / apparent_size_px``. Provides the pseudo-depth used by
        the colour pipeline (which, unlike ArUco, has no direct 6-DOF pose).
        """
        if apparent_px <= 1e-6:
            return float("inf")
        return float(self.fx * true_size_m / apparent_px)
