"""Synthetic camera renderer for offline (CoppeliaSim-free) co-simulation.

Purpose
-------
Render what Robot B's end-effector camera would see, given the camera's world pose
and the object's world position, using the same pin-hole :class:`~vision.camera.
CameraModel` the real pipeline uses. This closes the visual-servoing loop entirely in
Python so the system can be validated and its tracking plots generated without a
running CoppeliaSim instance.

It also injects the robustness perturbations configured in
:class:`~config.RobustnessConfig` (sensor noise, lighting gain, occlusion, motion
blur), which the failure/stress test-suite exercises.

Limitations
-----------
Renders the coloured-object appearance (a filled square scaled by depth); it is a
geometric stand-in for a physically-rendered frame, sufficient to drive and verify
the IBVS controller. The full photorealistic image comes from CoppeliaSim in the
online mode.
"""

from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from config import CONFIG, RobustnessConfig
from utilities.transforms import invert_transform, transform_point
from vision.camera import CameraModel


class SyntheticRenderer:
    """Render the object as seen by a moving pin-hole camera."""

    def __init__(self, camera: Optional[CameraModel] = None,
                 robustness: Optional[RobustnessConfig] = None) -> None:
        self.camera = camera or CameraModel()
        self.rb = robustness or CONFIG.robustness
        self.w, self.h = self.camera.width, self.camera.height
        # BGR colour of the object (config stores RGB in 0..1).
        r, g, b = CONFIG.obj.color_rgb
        self.color_bgr = (int(b * 255), int(g * 255), int(r * 255))

    def render(self, T_world_cam: np.ndarray, obj_pos_world: np.ndarray,
               t: float = 0.0) -> np.ndarray:
        """Return a BGR image of the object from the camera at ``T_world_cam``."""
        img = np.full((self.h, self.w, 3), 25, dtype=np.uint8)

        # Optional injected total loss of the object.
        if 0 <= self.rb.inject_object_disappear_at_s <= t:
            return self._perturb(img)

        T_cam_world = invert_transform(T_world_cam)
        p_cam = transform_point(T_cam_world, np.asarray(obj_pos_world, dtype=float))
        Z = float(p_cam[2])
        if Z <= self.camera.cfg.near_clip:                 # behind / too close
            return self._perturb(img)
        try:
            uv = self.camera.project(p_cam)
        except ValueError:
            return self._perturb(img)
        if not np.all(np.isfinite(uv)):
            return self._perturb(img)
        u, v = int(round(uv[0])), int(round(uv[1]))

        apparent = self.camera.fx * max(CONFIG.obj.size) / Z   # px
        half = max(2, int(apparent / 2))
        if u + half < 0 or u - half >= self.w or v + half < 0 or v - half >= self.h:
            return self._perturb(img)                      # out of frame

        cv2.rectangle(img, (u - half, v - half), (u + half, v + half),
                      self.color_bgr, -1)
        return self._perturb(img, occlude_box=(u, v, half))

    # ------------------------------------------------------------------ #
    def _perturb(self, img: np.ndarray, occlude_box=None) -> np.ndarray:
        """Apply configured robustness perturbations to a rendered frame."""
        rb = self.rb
        if occlude_box is not None and rb.occlusion_fraction > 0:
            u, v, half = occlude_box
            cut = int(2 * half * rb.occlusion_fraction)
            img[max(0, v - half):v - half + cut, :] = 25   # occlude a horizontal band
        if rb.lighting_gain != 1.0:
            img = np.clip(img.astype(float) * rb.lighting_gain, 0, 255).astype(np.uint8)
        if rb.motion_blur_kernel and rb.motion_blur_kernel > 1:
            k = rb.motion_blur_kernel
            kernel = np.zeros((k, k)); kernel[k // 2, :] = 1.0 / k
            img = cv2.filter2D(img, -1, kernel)
        if rb.image_gaussian_noise_std > 0:
            noise = np.random.normal(0, rb.image_gaussian_noise_std, img.shape)
            img = np.clip(img.astype(float) + noise, 0, 255).astype(np.uint8)
        return img
