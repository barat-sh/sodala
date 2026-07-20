"""HSV colour-blob object detector.

Purpose
-------
Detect the coloured object in a BGR image using the classic CV pipeline requested by
the assignment:

    image -> HSV -> threshold -> morphology -> contours -> largest contour ->
    centroid -> bounding box -> orientation

Algorithm
---------
1. Convert BGR to HSV (illumination-robust colour segmentation).
2. Threshold against one or two HSV ranges (red wraps around H=0/180, so two ranges
   are OR-ed together).
3. Morphological open+close removes speckle noise and fills holes.
4. Extract external contours; reject those below ``min_contour_area_px``.
5. Take the largest contour; compute its image moments (centroid), axis-aligned
   bounding box, and a ``minAreaRect`` for orientation.

Inputs / Outputs
----------------
``detect(bgr_image)`` -> :class:`~vision.features.Detection`.

Complexity
----------
O(P) in the number of pixels P (thresholding + morphology dominate).

Limitations
-----------
Colour segmentation is sensitive to strong lighting changes and coloured clutter;
the ArUco detector is the robust alternative for pose. A Kalman filter downstream
mitigates transient dropouts.
"""

from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from config import CONFIG, VisionConfig
from vision.features import Detection


class ColorDetector:
    """Detect the object by HSV colour segmentation."""

    def __init__(self, cfg: Optional[VisionConfig] = None) -> None:
        self.cfg = cfg or CONFIG.vision
        k = self.cfg.morph_kernel_size
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))

    # ------------------------------------------------------------------ #
    def _mask(self, bgr: np.ndarray) -> np.ndarray:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(self.cfg.hsv_lower_1),
                           np.array(self.cfg.hsv_upper_1))
        # Optional second range (for hues that wrap around, e.g. red).
        if self.cfg.hsv_lower_2 is not None:
            mask2 = cv2.inRange(hsv, np.array(self.cfg.hsv_lower_2),
                                np.array(self.cfg.hsv_upper_2))
            mask = cv2.bitwise_or(mask, mask2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel,
                                iterations=self.cfg.morph_iterations)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel,
                                iterations=self.cfg.morph_iterations)
        return mask

    def detect(self, bgr: np.ndarray) -> Detection:
        """Return a :class:`Detection` for the largest matching blob."""
        mask = self._mask(bgr)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                       cv2.CHAIN_APPROX_SIMPLE)
        contours = [c for c in contours
                    if cv2.contourArea(c) >= self.cfg.min_contour_area_px]
        if not contours:
            return Detection(found=False)
        c = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(c))

        M = cv2.moments(c)
        if M["m00"] <= 0:
            return Detection(found=False)
        cx = M["m10"] / M["m00"]
        cy = M["m01"] / M["m00"]

        x, y, w, h = cv2.boundingRect(c)
        (_, _), (_, _), angle = cv2.minAreaRect(c)

        return Detection(
            found=True,
            centroid_px=np.array([cx, cy]),
            bbox=(int(x), int(y), int(w), int(h)),
            area_px=area,
            orientation_deg=float(angle),
            apparent_size_px=float(max(w, h)),
            corners=c.reshape(-1, 2).astype(float),
        )
