# sodala

**Decentralized Visual-Guided Dual-Arm Synchronization** — a CoppeliaSim simulation in
which a UR5 (Robot A) picks and moves a marked object along prescribed motion patterns,
and a Franka Panda (Robot B) tracks it using **camera images only**, with no shared
state between the robots.

This repository contains **two implementations** of the same task (the assignment
permits any simulator):

### 1. `dualarm_solution/` — PyBullet (runnable & verified) ✅ recommended
Runs fully **headless** and produces a demo video, result figures and metrics with no
GUI. This is the solution to run and submit.
```bash
cd dualarm_solution
pip install -r requirements.txt
cd src && python run_demo.py && python make_plots.py && python make_flowchart.py
# -> dualarm_solution/outputs/ : demo.mp4, figures, metrics.json
```
- Quick start & results: [`dualarm_solution/README.md`](dualarm_solution/README.md)
- Report: [`dualarm_solution/report.md`](dualarm_solution/report.md)

Verified here: pickup **16.75 s → 4.21 s** (time-optimal), pattern periods 1.57 s /
2.82 s, ~93 % tracking detection availability.

### 2. `robotics_project/` — CoppeliaSim variant
A modular CoppeliaSim (ZeroMQ Remote API) implementation with an offline synthetic
co-simulation and a full test suite (57 tests). Use if CoppeliaSim is required.
```bash
cd robotics_project
pip install -r requirements.txt
python main.py --offline        # runs without CoppeliaSim; generates tracking plots
python main.py --online         # requires a running CoppeliaSim
pytest tests/ -q
```
- Quick start: [`robotics_project/README.md`](robotics_project/README.md)
- Report: [`robotics_project/report/report.md`](robotics_project/report/report.md)
