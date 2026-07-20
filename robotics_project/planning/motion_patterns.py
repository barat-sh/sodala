"""Parametric motion-pattern generator for Robot A.

Purpose
-------
Produce the object trajectory that Robot A executes while holding the object. All
patterns are drawn in a configurable *vertical* plane (the reference plane of the
assignment's Figure 1) with an additional sinusoidal (or, for the helix, linear)
oscillation in the direction perpendicular to that plane.

Supported patterns (switch via ``config.MotionConfig.pattern``)
---------------------------------------------------------------
- circle, ellipse
- lissajous / infinity  (figure-eight: x = A sin(a t + delta), y = B sin(b t))
- spiral (radius grows linearly with angle)
- helix (circle in-plane + linear advance perpendicular)

Mathematics
-----------
An orthonormal in-plane basis ``(e_u, e_v)`` and out-of-plane axis ``e_w`` are
derived from the plane normal. The world position is::

    p(t) = center + u(t) e_u + v(t) e_v + w(t) e_w

Velocity and acceleration are returned analytically (exact derivatives), giving the
controller a smooth feed-forward reference.

Complexity
----------
O(1) per sample.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from config import CONFIG, MotionConfig, MotionPattern


class MotionPatternGenerator:
    """Evaluate a configured motion pattern and its derivatives at time ``t``."""

    def __init__(self, cfg: Optional[MotionConfig] = None) -> None:
        self.cfg = cfg or CONFIG.motion
        self.center = np.asarray(self.cfg.center, dtype=float)
        self.e_u, self.e_v, self.e_w = self._plane_basis(self.cfg.plane_normal)

    # ------------------------------------------------------------------ #
    @staticmethod
    def _plane_basis(normal) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Orthonormal basis: e_u (horizontal in-plane), e_v (vertical in-plane),
        e_w (out-of-plane == normal)."""
        n = np.asarray(normal, dtype=float)
        n = n / (np.linalg.norm(n) + 1e-12)
        up = np.array([0.0, 0.0, 1.0])
        if abs(np.dot(up, n)) > 0.99:            # plane is (near) horizontal
            up = np.array([0.0, 1.0, 0.0])
        e_v = up - np.dot(up, n) * n             # vertical component in-plane
        e_v /= (np.linalg.norm(e_v) + 1e-12)
        e_u = np.cross(e_v, n)                    # horizontal in-plane
        e_u /= (np.linalg.norm(e_u) + 1e-12)
        return e_u, e_v, n

    # ------------------------------------------------------------------ #
    def _uvw(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return in-plane/out-of-plane coordinates and their 1st/2nd derivatives.

        Each returned array is ``[u, v, w]`` for position, velocity, acceleration.
        """
        c = self.cfg
        w = c.omega
        wp = c.omega_perp
        Ax, Az, Ap = c.amplitude_x, c.amplitude_z, c.amplitude_perp
        pat = MotionPattern(c.pattern)

        # Out-of-plane sinusoid (shared by all planar patterns).
        w_pos = Ap * np.sin(wp * t)
        w_vel = Ap * wp * np.cos(wp * t)
        w_acc = -Ap * wp ** 2 * np.sin(wp * t)

        if pat == MotionPattern.CIRCLE:
            u, ud, udd = Ax * np.cos(w * t), -Ax * w * np.sin(w * t), -Ax * w ** 2 * np.cos(w * t)
            v, vd, vdd = Ax * np.sin(w * t), Ax * w * np.cos(w * t), -Ax * w ** 2 * np.sin(w * t)
        elif pat == MotionPattern.ELLIPSE:
            u, ud, udd = Ax * np.cos(w * t), -Ax * w * np.sin(w * t), -Ax * w ** 2 * np.cos(w * t)
            v, vd, vdd = Az * np.sin(w * t), Az * w * np.cos(w * t), -Az * w ** 2 * np.sin(w * t)
        elif pat in (MotionPattern.LISSAJOUS, MotionPattern.INFINITY):
            a, b, d = c.lissajous_a, c.lissajous_b, c.lissajous_delta
            u = Ax * np.sin(a * w * t + d)
            ud = Ax * a * w * np.cos(a * w * t + d)
            udd = -Ax * (a * w) ** 2 * np.sin(a * w * t + d)
            v = Az * np.sin(b * w * t)
            vd = Az * b * w * np.cos(b * w * t)
            vdd = -Az * (b * w) ** 2 * np.sin(b * w * t)
        elif pat == MotionPattern.SPIRAL:
            g = c.spiral_growth
            r = g * w * t
            rd = g * w
            u = r * np.cos(w * t)
            ud = rd * np.cos(w * t) - r * w * np.sin(w * t)
            udd = -2 * rd * w * np.sin(w * t) - r * w ** 2 * np.cos(w * t)
            v = r * np.sin(w * t)
            vd = rd * np.sin(w * t) + r * w * np.cos(w * t)
            vdd = 2 * rd * w * np.cos(w * t) - r * w ** 2 * np.sin(w * t)
        elif pat == MotionPattern.HELIX:
            u, ud, udd = Ax * np.cos(w * t), -Ax * w * np.sin(w * t), -Ax * w ** 2 * np.cos(w * t)
            v, vd, vdd = Ax * np.sin(w * t), Ax * w * np.cos(w * t), -Ax * w ** 2 * np.sin(w * t)
            # Linear advance perpendicular to plane replaces the sinusoid.
            w_pos, w_vel, w_acc = c.helix_pitch * w * t, c.helix_pitch * w, 0.0
        else:  # pragma: no cover - guarded by enum
            raise ValueError(f"Unknown motion pattern: {c.pattern}")

        return (np.array([u, v, w_pos]),
                np.array([ud, vd, w_vel]),
                np.array([udd, vdd, w_acc]))

    # ------------------------------------------------------------------ #
    def position(self, t: float) -> np.ndarray:
        p, _, _ = self._uvw(t)
        return self.center + p[0] * self.e_u + p[1] * self.e_v + p[2] * self.e_w

    def velocity(self, t: float) -> np.ndarray:
        _, d, _ = self._uvw(t)
        return d[0] * self.e_u + d[1] * self.e_v + d[2] * self.e_w

    def acceleration(self, t: float) -> np.ndarray:
        _, _, a = self._uvw(t)
        return a[0] * self.e_u + a[1] * self.e_v + a[2] * self.e_w

    def sample(self, t_array: np.ndarray) -> np.ndarray:
        """Return an (N,3) array of world positions along the pattern."""
        return np.array([self.position(float(t)) for t in t_array])
