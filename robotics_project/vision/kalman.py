"""Constant-velocity Kalman filter for 2-D centroid tracking.

Purpose
-------
Smooth the measured pixel centroid and provide short-horizon prediction so tracking
survives brief detection dropouts (occlusion, motion blur, frame drops). State is
``[u, v, u_dot, v_dot]``; measurement is the pixel centroid ``[u, v]``.

Model
-----
- Prediction (constant velocity): ``x_{k+1} = F x_k`` with ``F`` embedding ``dt``.
- Correction: standard Kalman update using measurement matrix ``H`` selecting ``u,v``.
- On a missed detection, only the prediction step runs (dead-reckoning).

Mathematics
-----------
``P^- = F P F^T + Q``; ``K = P^- H^T (H P^- H^T + R)^{-1}``;
``x = x^- + K (z - H x^-)``; ``P = (I - K H) P^-``.

Limitations
-----------
Constant-velocity assumption; strong accelerations (pattern reversals) are tracked
with a small lag, which the process-noise ``Q`` trades off against smoothing.
"""

from __future__ import annotations

from typing import Optional

import numpy as np

from config import CONFIG, VisionConfig


class CentroidKalman:
    """4-state constant-velocity Kalman filter over the pixel centroid."""

    def __init__(self, dt: float, cfg: Optional[VisionConfig] = None) -> None:
        self.cfg = cfg or CONFIG.vision
        self.dt = dt
        self.F = np.array([[1, 0, dt, 0],
                           [0, 1, 0, dt],
                           [0, 0, 1, 0],
                           [0, 0, 0, 1]], dtype=float)
        self.H = np.array([[1, 0, 0, 0],
                           [0, 1, 0, 0]], dtype=float)
        self.Q = np.eye(4) * self.cfg.kalman_process_noise
        self.R = np.eye(2) * self.cfg.kalman_measurement_noise
        self.P = np.eye(4)
        self.x = np.zeros(4)
        self._initialised = False

    def initialise(self, uv: np.ndarray) -> None:
        self.x = np.array([uv[0], uv[1], 0.0, 0.0], dtype=float)
        self.P = np.eye(4)
        self._initialised = True

    def predict(self) -> np.ndarray:
        """Advance the state one step; returns the predicted centroid."""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        return self.x[:2].copy()

    def update(self, uv: Optional[np.ndarray]) -> np.ndarray:
        """Run predict, then correct with ``uv`` if a measurement is available."""
        if not self._initialised:
            if uv is None:
                return self.x[:2].copy()
            self.initialise(uv)
            return self.x[:2].copy()
        self.predict()
        if uv is not None:
            z = np.asarray(uv, dtype=float)
            y = z - self.H @ self.x
            S = self.H @ self.P @ self.H.T + self.R
            K = self.P @ self.H.T @ np.linalg.inv(S)
            self.x = self.x + K @ y
            self.P = (np.eye(4) - K @ self.H) @ self.P
        return self.x[:2].copy()
