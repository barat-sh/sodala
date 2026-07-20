"""Shared vision data types.

Purpose
-------
Small dataclasses passed between the detectors, pose estimator, Kalman filter and
the visual-servoing controller, so those modules stay decoupled.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np


@dataclass
class Detection:
    """Result of detecting the object in a single image.

    Attributes
    ----------
    found : whether the object was detected.
    centroid_px : (u, v) pixel centroid.
    bbox : (x, y, w, h) axis-aligned bounding box in pixels.
    area_px : detected area (pixels).
    orientation_deg : in-plane orientation of the object (degrees), or None.
    apparent_size_px : characteristic apparent size (e.g. bbox height) in pixels.
    corners : optional Nx2 marker/contour corner pixels (used by ArUco/solvePnP).
    pose : optional 4x4 object pose in the camera frame (ArUco only).
    """

    found: bool
    centroid_px: np.ndarray = field(default_factory=lambda: np.zeros(2))
    bbox: tuple = (0, 0, 0, 0)
    area_px: float = 0.0
    orientation_deg: Optional[float] = None
    apparent_size_px: float = 0.0
    corners: Optional[np.ndarray] = None
    pose: Optional[np.ndarray] = None


@dataclass
class VisionResult:
    """Output of the full vision pipeline for one frame."""

    detection: Detection
    # Feature error used by IBVS: normalised centroid offset + size error.
    feature_error: np.ndarray = field(default_factory=lambda: np.zeros(3))
    depth_estimate: float = float("nan")
    filtered_centroid_px: Optional[np.ndarray] = None
    timestamp: float = 0.0
