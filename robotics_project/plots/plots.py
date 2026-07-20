"""Plot generation from logged run records.

Purpose
-------
Turn the flat per-step records produced by :class:`~utilities.logger.DataLogger`
into the figures required by the technical report: tracking/pixel/feature error,
depth, per-joint positions for both robots, and the object 3-D path. All figures are
written as PNGs under ``report/figures/`` using a non-interactive backend so they can
be generated headless.

Inputs / Outputs
----------------
``generate_all(records, outdir)`` writes PNG files and returns the list of paths.
"""

from __future__ import annotations

import os
from typing import Dict, List, Optional

import matplotlib
matplotlib.use("Agg")            # headless
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np               # noqa: E402

_DEFAULT_OUTDIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               "report", "figures")


def _col(records: List[Dict], key: str) -> np.ndarray:
    return np.array([r.get(key, np.nan) for r in records], dtype=float)


def _joint_cols(records: List[Dict], prefix: str) -> List[str]:
    keys = set()
    for r in records:
        keys.update(k for k in r if k.startswith(prefix))
    return sorted(keys)


def generate_all(records: List[Dict], outdir: Optional[str] = None) -> List[str]:
    """Generate every report figure from ``records``; returns the file paths."""
    if not records:
        return []
    outdir = outdir or _DEFAULT_OUTDIR
    os.makedirs(outdir, exist_ok=True)
    t = _col(records, "t")
    paths: List[str] = []

    def _save(fig, name):
        p = os.path.join(outdir, name)
        fig.tight_layout()
        fig.savefig(p, dpi=130)
        plt.close(fig)
        paths.append(p)

    # 1. Pixel (tracking) error.
    pix = _col(records, "pixel_error")
    if np.any(~np.isnan(pix)):
        fig, ax = plt.subplots(figsize=(7, 3.5))
        ax.plot(t, pix, color="#c0392b")
        ax.set(xlabel="time [s]", ylabel="pixel error [px]",
               title="Robot B tracking error (image centroid offset)")
        ax.grid(alpha=0.3)
        _save(fig, "pixel_error.png")

    # 2. IBVS feature error.
    fe = _col(records, "feature_error")
    if np.any(~np.isnan(fe)):
        fig, ax = plt.subplots(figsize=(7, 3.5))
        ax.plot(t, fe, color="#2c3e50")
        ax.set(xlabel="time [s]", ylabel="||e|| (feature)",
               title="IBVS feature-error norm")
        ax.grid(alpha=0.3)
        _save(fig, "feature_error.png")

    # 3. Estimated depth.
    depth = _col(records, "depth")
    if np.any(~np.isnan(depth)):
        fig, ax = plt.subplots(figsize=(7, 3.5))
        ax.plot(t, depth, color="#16a085")
        ax.set(xlabel="time [s]", ylabel="depth [m]",
               title="Estimated object depth (standoff)")
        ax.grid(alpha=0.3)
        _save(fig, "depth.png")

    # 4. Object 3-D path.
    ox, oy, oz = _col(records, "objx"), _col(records, "objy"), _col(records, "objz")
    if np.any(~np.isnan(ox)):
        fig = plt.figure(figsize=(6, 5))
        ax = fig.add_subplot(111, projection="3d")
        ax.plot(ox, oy, oz, color="#8e44ad")
        ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]",
               title="Object trajectory (world frame)")
        _save(fig, "object_path_3d.png")

    # 5. Robot B joint trajectories.
    for prefix, title, fname in [("qb", "Robot B (Panda) joint positions", "panda_joints.png"),
                                 ("qa", "Robot A (UR5) joint positions", "ur5_joints.png")]:
        cols = _joint_cols(records, prefix)
        if cols:
            fig, ax = plt.subplots(figsize=(7, 3.8))
            for c in cols:
                ax.plot(t, _col(records, c), label=c)
            ax.set(xlabel="time [s]", ylabel="joint angle [rad]", title=title)
            ax.legend(ncol=4, fontsize=7)
            ax.grid(alpha=0.3)
            _save(fig, fname)

    return paths


def plot_trajectory_profiles(profiles: Dict[str, "object"], joint: int = 0,
                             outdir: Optional[str] = None) -> str:
    """Plot position/velocity/acceleration of one joint for several planners.

    ``profiles`` maps a planner name to a Trajectory-like object with ``t, q, qd,
    qdd`` arrays. Used for the time-optimal-vs-baseline comparison figure.
    """
    outdir = outdir or _DEFAULT_OUTDIR
    os.makedirs(outdir, exist_ok=True)
    fig, axes = plt.subplots(3, 1, figsize=(7.5, 7), sharex=True)
    for name, tr in profiles.items():
        axes[0].plot(tr.t, tr.q[:, joint], label=name)
        axes[1].plot(tr.t, tr.qd[:, joint], label=name)
        axes[2].plot(tr.t, tr.qdd[:, joint], label=name)
    axes[0].set(ylabel="q [rad]", title=f"Trajectory comparison (joint {joint})")
    axes[1].set(ylabel="qd [rad/s]")
    axes[2].set(ylabel="qdd [rad/s^2]", xlabel="time [s]")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    p = os.path.join(outdir, "trajectory_comparison.png")
    fig.tight_layout(); fig.savefig(p, dpi=130); plt.close(fig)
    return p


def plot_optimization_bars(results: Dict[str, Dict[str, float]],
                           outdir: Optional[str] = None) -> str:
    """Bar chart of duration and energy proxy per planner."""
    outdir = outdir or _DEFAULT_OUTDIR
    os.makedirs(outdir, exist_ok=True)
    names = list(results.keys())
    durations = [results[n]["duration_s"] for n in names]
    energies = [results[n]["energy_proxy"] for n in names]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9, 3.6))
    a1.bar(names, durations, color="#2980b9"); a1.set(title="Duration [s]")
    a2.bar(names, energies, color="#e67e22"); a2.set(title="Energy proxy")
    for ax in (a1, a2):
        ax.tick_params(axis="x", rotation=30, labelsize=7)
        ax.grid(alpha=0.3, axis="y")
    p = os.path.join(outdir, "optimization_comparison.png")
    fig.tight_layout(); fig.savefig(p, dpi=130); plt.close(fig)
    return p
