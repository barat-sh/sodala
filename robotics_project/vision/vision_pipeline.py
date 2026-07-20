"""End-to-end vision pipeline for Robot B.

Purpose
-------
Compose the camera model, detector (colour or ArUco per config), Kalman filter and
pose estimator into a single ``process(image, t)`` call returning a
:class:`~vision.features.VisionResult`. This is the *only* information Robot B uses to
track the object -- the embodiment of the vision-only decentralization contract.

Flow
----
    image -> detector -> (Kalman smoothing/prediction) -> pose/feature estimate

On a missed detection the Kalman filter dead-reckons for a short grace period so
transient occlusions/frame-drops do not immediately abort tracking.

Inputs / Outputs
----------------
``process(bgr_image, timestamp)`` -> :class:`VisionResult`.
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from config import CONFIG, VisionConfig, DetectionMode
from utilities.logger import get_logger
from vision.camera import CameraModel
from vision.detector_color import ColorDetector
from vision.features import Detection, VisionResult
from vision.kalman import CentroidKalman
from vision.pose_estimator import PoseEstimator

_log = get_logger("VisionPipeline")


class VisionPipeline:
    """Full perception front-end producing IBVS features from a raw image."""

    def __init__(self, dt: float, cfg: Optional[VisionConfig] = None,
                 camera: Optional[CameraModel] = None) -> None:
        self.cfg = cfg or CONFIG.vision
        self.camera = camera or CameraModel()
        self.pose_estimator = PoseEstimator(self.camera)
        self.kalman = CentroidKalman(dt) if self.cfg.use_kalman else None

        if self.cfg.detection_mode == DetectionMode.ARUCO:
            from vision.detector_aruco import ArucoDetector
            self.detector = ArucoDetector(self.camera)
        else:
            self.detector = ColorDetector()

    # ------------------------------------------------------------------ #
    def process(self, bgr: np.ndarray, timestamp: float = 0.0) -> VisionResult:
        det: Detection = self.detector.detect(bgr)

        filtered = None
        if self.kalman is not None:
            if det.found:
                filtered = self.kalman.update(det.centroid_px)
            elif self.kalman._initialised:
                # Dead-reckon: predict-only during a brief loss of an existing track.
                filtered = self.kalman.update(None)
                det = Detection(found=False, centroid_px=filtered)
            # else: no track was ever established -> filtered stays None (truly lost)

        if not det.found and filtered is None:
            return VisionResult(detection=det, timestamp=timestamp)

        # Use the filtered centroid for feature computation when available.
        if det.found and filtered is not None:
            det.centroid_px = filtered

        feature_err = (self.pose_estimator.feature_error(det)
                       if det.found else np.zeros(3))
        depth = self.pose_estimator.depth(det) if det.found else float("nan")
        return VisionResult(
            detection=det,
            feature_error=feature_err,
            depth_estimate=depth,
            filtered_centroid_px=filtered,
            timestamp=timestamp,
        )
