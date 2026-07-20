"""Tests for the optimization comparison and energy metrics."""

import numpy as np

from optimization.compare import compare_point_to_point, format_table
from optimization.min_energy import MinimumEnergyPlanner
from optimization.min_jerk import MinimumJerkPlanner
from utilities.metrics import trajectory_energy


def test_compare_produces_all_planners():
    v_max = np.array([2.0] * 6)
    a_max = np.array([8.0] * 6)
    q0 = np.zeros(6)
    q1 = np.array([1.0, -1.2, 0.8, -0.5, 0.9, -1.1])
    res = compare_point_to_point(q0, q1, v_max, a_max, naive_duration=4.0)
    for k in ("naive_cubic", "min_jerk_quintic", "min_energy", "time_optimal"):
        assert k in res
        assert res[k]["duration_s"] > 0


def test_time_optimal_is_fastest():
    v_max = np.array([2.0] * 3)
    a_max = np.array([8.0] * 3)
    res = compare_point_to_point(np.zeros(3), np.array([1.0, 1.0, 1.0]),
                                 v_max, a_max, naive_duration=5.0)
    durations = {k: v["duration_s"] for k, v in res.items()}
    assert durations["time_optimal"] == min(durations.values())


def test_energy_decreases_with_duration():
    """Longer moves cost less energy (E ~ integral of qdd^2)."""
    planner = MinimumJerkPlanner()
    q0, q1 = np.zeros(3), np.array([1.0, 1.0, 1.0])
    e_fast = trajectory_energy(planner.plan(q0, q1, duration=2.0).qdd, 0.02)
    e_slow = trajectory_energy(planner.plan(q0, q1, duration=6.0).qdd, 0.02)
    assert e_slow < e_fast


def test_min_energy_not_worse_than_quintic():
    me = MinimumEnergyPlanner()
    mj = MinimumJerkPlanner()
    q0, q1 = np.zeros(4), np.array([0.5, -0.5, 1.0, -1.0])
    e_me = trajectory_energy(me.plan(q0, q1, duration=3.0).qdd, 0.02)
    e_mj = trajectory_energy(mj.plan(q0, q1, duration=3.0).qdd, 0.02)
    assert e_me <= e_mj + 1e-9


def test_format_table_renders_markdown():
    res = compare_point_to_point(np.zeros(2), np.array([1.0, 0.5]),
                                 np.array([2.0, 2.0]), np.array([5.0, 5.0]))
    table = format_table(res)
    assert table.startswith("| Planner |")
    assert "time_optimal" in table
