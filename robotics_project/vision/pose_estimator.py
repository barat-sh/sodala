"""Object pose estimation from a detection.

Purpose
-------
Turn a :class:`~vision.features.Detection` into a 3-D estimate of the object relative
to the camera, plus the normalised image-feature error consumed by the IBVS control
law. Two paths:

- **ArUco**: the detection already carries a full 6-DOF ``pose`` (from solvePnP); we
  use it directly.
- **Colour**: no direct orientation; depth is inferred from apparent size
  (``Z = f * true_size / apparent_px``) and the 3-D position is back-projected from
  the centroid ray at that depth.

Feature error
-------------
IBVS regulates a 3-vector feature ``s = [x, y, a]`` where ``(x, y)`` is the
normalised centroid and ``a`` is an apparent-size term (proxy for depth/standoff).
The error ``e = s - s*`` drives the controller toward the desired standoff and
centring.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from config import CONFIG, ControlConfig
from vision.camera import CameraModel
from vision.features import Detection


class PoseEstimator:
    """Estimate object depth/position and the IBVS feature error."""

    def __init__(self, camera: CameraModel,
                 control_cfg: Optional[ControlConfig] = None) -> None:
        self.camera = camera
        self.ctrl = control_cfg or CONFIG.control
        self.true_size_m = max(CONFIG.obj.size)

    # ------------------------------------------------------------------ #
    def depth(self, det: Detection) -> float:
        """Estimate object depth (metres) in the camera frame, clamped to a safe
        range so the IBVS interaction matrix stays well-conditioned."""
        if det.pose is not None:                 # ArUco: exact translation Z
            z = float(det.pose[2, 3])
        else:
            z = self.camera.depth_from_apparent_size(det.apparent_size_px,
                                                     self.true_size_m)
        if not np.isfinite(z):
            return self.ctrl.max_depth
        return float(np.clip(z, self.ctrl.min_depth, self.ctrl.max_depth))

    def position_camera(self, det: Detection) -> np.ndarray:
        """3-D object position in the camera frame."""
        if det.pose is not None:
            return det.pose[:3, 3].copy()
        return self.camera.backproject(det.centroid_px, self.depth(det))

    def feature_error(self, det: Detection) -> np.ndarray:
        """Return the 3-vector IBVS feature error ``[ex, ey, e_size]``.

        ``ex, ey`` = normalised centroid minus desired centroid; ``e_size`` =
        (current apparent height fraction) minus desired -- positive when the object
        is closer than the desired standoff.
        """
        x, y = self.camera.pixel_to_normalized(det.centroid_px)
        des = self.ctrl.desired_centroid
        ex = x - des[0]
        ey = y - des[1]
        size_frac = det.apparent_size_px / float(self.camera.height)
        e_size = size_frac - self.ctrl.desired_object_height_frac
        return np.array([ex, ey, e_size])
