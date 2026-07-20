"""Regenerate every figure and table used by the technical report.

Runs the offline co-simulation (tracking figures), the optimization comparison
(duration/energy bar chart, trajectory-profile figure) and writes a Markdown metrics
table. Reproducible entry point:

    python report/generate_report_assets.py

Outputs land in ``report/figures/`` and ``logs/``.
"""

from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from config import CONFIG
import main as app
from optimization.compare import compare_point_to_point, format_table
from optimization.min_jerk import MinimumJerkPlanner
from optimization.time_optimal import TimeOptimalPlanner
from planning.trajectory import JointTrajectory, TrajectoryConfig
from plots.plots import plot_optimization_bars, plot_trajectory_profiles
from utilities.logger import get_logger

_log = get_logger("report-assets")
_FIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")


def main() -> None:
    os.makedirs(_FIG, exist_ok=True)

    # 1. Tracking figures from a full offline run.
    _log.info("Running offline co-simulation for tracking figures ...")
    app.run_offline(duration=30.0)

    # 2. Optimization comparison on a representative UR5 transfer move.
    q0 = np.array(CONFIG.ur5.home_config)
    q1 = q0 + np.array([1.2, -0.9, 1.0, -0.7, 0.5, 0.8])
    v_max = CONFIG.ur5.max_joint_velocity
    a_max = CONFIG.ur5.max_joint_acceleration
    results = compare_point_to_point(q0, q1, v_max, a_max, naive_duration=4.0)
    plot_optimization_bars(results)

    naive = JointTrajectory(TrajectoryConfig(profile="cubic")).generate(
        q0, q1, duration=4.0)
    min_jerk = MinimumJerkPlanner().plan(q0, q1, duration=4.0)
    time_opt, _ = TimeOptimalPlanner(v_max, a_max).plan(q0, q1)
    plot_trajectory_profiles({"naive_cubic": naive, "min_jerk": min_jerk,
                              "time_optimal": time_opt}, joint=0)

    # 3. Markdown comparison table.
    table = format_table(results)
    with open(os.path.join(_FIG, "optimization_table.md"), "w") as fh:
        fh.write(table + "\n")
    _log.info("Optimization comparison:\n%s", table)
    _log.info("Report assets written to %s", _FIG)


if __name__ == "__main__":
    main()
