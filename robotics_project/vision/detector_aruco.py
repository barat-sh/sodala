"""ArUco marker detector with full 6-DOF pose (solvePnP).

Purpose
-------
Robust alternative to colour segmentation: detect an ArUco fiducial on the object and
recover its full 6-DOF pose in the camera frame via ``cv2.solvePnP``. Marker corners
give a well-conditioned PnP problem, so orientation is observed directly (unlike the
colour pipeline's pseudo-depth).

Algorithm
---------
1. Detect markers with ``cv2.aruco.detectMarkers``.
2. Keep the marker whose id matches the configured object id (if present).
3. Solve PnP against the known square marker geometry to get rotation/translation.
4. Return centroid (corner mean), bbox, and a 4x4 camera-frame pose.

Inputs / Outputs
----------------
``detect(bgr_image)`` -> :class:`~vision.features.Detection` (with ``pose`` set).

Limitations
-----------
Requires the ``opencv-contrib-python`` build (provides ``cv2.aruco``). Falls back
gracefully (``found=False``) if the module is unavailable.
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from config import CONFIG, ObjectConfig, VisionConfig
from utilities.logger import get_logger
from vision.camera import CameraModel
from vision.features import Detection

_log = get_logger("ArucoDetector")

try:
    import cv2
    _HAS_ARUCO = hasattr(cv2, "aruco")
except Exception:  # pragma: no cover
    _HAS_ARUCO = False


class ArucoDetector:
    """Detect an ArUco marker and estimate its 6-DOF pose."""

    def __init__(self, camera: CameraModel,
                 vision_cfg: Optional[VisionConfig] = None,
                 object_cfg: Optional[ObjectConfig] = None) -> None:
        if not _HAS_ARUCO:  # pragma: no cover
            raise ImportError("cv2.aruco unavailable; install opencv-contrib-python")
        self.camera = camera
        self.vision_cfg = vision_cfg or CONFIG.vision
        self.object_cfg = object_cfg or CONFIG.obj
        dict_id = getattr(cv2.aruco, self.object_cfg.aruco_dictionary)
        self._dict = cv2.aruco.getPredefinedDictionary(dict_id)
        # OpenCV >= 4.7 uses ArucoDetector; older uses DetectorParameters_create.
        try:
            self._params = cv2.aruco.DetectorParameters()
            self._detector = cv2.aruco.ArucoDetector(self._dict, self._params)
            self._new_api = True
        except AttributeError:  # pragma: no cover - old OpenCV
            self._params = cv2.aruco.DetectorParameters_create()
            self._new_api = False
        self._marker_len = self.object_cfg.aruco_marker_length

    def _object_points(self) -> np.ndarray:
        """Marker corner coordinates in the marker frame (centre origin, z=0)."""
        h = self._marker_len / 2.0
        return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]],
                        dtype=np.float32)

    def detect(self, bgr: np.ndarray) -> Detection:
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if self._new_api:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:  # pragma: no cover
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict,
                                                      parameters=self._params)
        if ids is None or len(ids) == 0:
            return Detection(found=False)

        ids = ids.flatten()
        want = self.object_cfg.aruco_id
        idx = int(np.where(ids == want)[0][0]) if want in ids else 0
        pts = corners[idx].reshape(-1, 2).astype(np.float32)

        ok, rvec, tvec = cv2.solvePnP(self._object_points(), pts,
                                      self.camera.K, None,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        pose = None
        if ok:
            R, _ = cv2.Rodrigues(rvec)
            pose = np.eye(4)
            pose[:3, :3] = R
            pose[:3, 3] = tvec.ravel()

        centroid = pts.mean(axis=0)
        x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
        return Detection(
            found=True,
            centroid_px=centroid,
            bbox=(int(x), int(y), int(w), int(h)),
            area_px=float(w * h),
            orientation_deg=None,
            apparent_size_px=float(max(w, h)),
            corners=pts,
            pose=pose,
        )
