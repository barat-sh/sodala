"""Compare naive vs optimized trajectories on time and energy.

Purpose
-------
Produce the quantitative comparison requested by the assignment: run the same
rest-to-rest move through the baseline (naive cubic) planner, the minimum-jerk
planner, the minimum-energy planner and the time-optimal planner, and report each
one's duration, peak velocity, peak acceleration and energy proxy.

Outputs
-------
``compare_point_to_point(...)`` -> ``dict`` keyed by planner name, each value a dict
of metrics. ``format_table(results)`` renders a Markdown comparison table.
"""

from __future__ import annotations

from typing import Dict, Optional, Sequence

import numpy as np

from config import CONFIG
from optimization.min_energy import MinimumEnergyPlanner
from optimization.min_jerk import MinimumJerkPlanner
from optimization.time_optimal import TimeOptimalPlanner
from planning.trajectory import JointTrajectory, TrajectoryConfig
from utilities.metrics import (peak_acceleration, peak_velocity,
                               trajectory_energy)


def _metrics(traj, dt: float, inertia: float) -> Dict[str, float]:
    return {
        "duration_s": round(traj.duration, 4),
        "peak_velocity": round(peak_velocity(traj.qd), 4),
        "peak_acceleration": round(peak_acceleration(traj.qdd), 4),
        "energy_proxy": round(trajectory_energy(traj.qdd, dt, inertia), 4),
        "n_samples": len(traj),
    }


def compare_point_to_point(q0: Sequence[float], q1: Sequence[float],
                           v_max: Sequence[float], a_max: Sequence[float],
                           naive_duration: Optional[float] = None
                           ) -> Dict[str, Dict[str, float]]:
    """Return metrics for naive, min-jerk, min-energy and time-optimal planners."""
    dt = CONFIG.trajectory.sample_dt
    inertia = CONFIG.optimization.joint_inertia
    naive_duration = naive_duration or CONFIG.trajectory.default_duration_s

    # Naive baseline: a cubic profile at a fixed, non-optimised duration.
    naive_cfg = TrajectoryConfig(profile="cubic", default_duration_s=naive_duration)
    naive = JointTrajectory(naive_cfg).generate(q0, q1, duration=naive_duration)

    min_jerk = MinimumJerkPlanner().plan(q0, q1, duration=naive_duration)
    min_energy = MinimumEnergyPlanner(inertia).plan(q0, q1, duration=naive_duration)
    time_opt, _ = TimeOptimalPlanner(v_max, a_max).plan(q0, q1)

    return {
        "naive_cubic": _metrics(naive, dt, inertia),
        "min_jerk_quintic": _metrics(min_jerk, dt, inertia),
        "min_energy": _metrics(min_energy, dt, inertia),
        "time_optimal": _metrics(time_opt, dt, inertia),
    }


def format_table(results: Dict[str, Dict[str, float]]) -> str:
    """Render a comparison dict as a Markdown table."""
    cols = ["duration_s", "peak_velocity", "peak_acceleration", "energy_proxy"]
    header = "| Planner | " + " | ".join(cols) + " |"
    sep = "|" + "---|" * (len(cols) + 1)
    rows = [header, sep]
    for name, m in results.items():
        rows.append("| " + name + " | " + " | ".join(f"{m[c]:g}" for c in cols) + " |")
    return "\n".join(rows)
