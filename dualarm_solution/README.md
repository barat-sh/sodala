# Dual-Arm Visual Synchronization — PyBullet (runnable, verified)

Decentralized visual-guided dual-arm synchronization, implemented in **PyBullet**
(headless, no GUI or display required). This is the **primary, verified** solution —
it runs end-to-end and produces a demo video, result figures and metrics. Your
assignment brief permits any simulator ("Gazebo, PyBullet, Isaac Sim, CoppeliaSim,
etc."); PyBullet is used here because it runs reproducibly headless.

- **Robot A** — UR5 (6-DoF) with a suction end-effector: picks a red cube, presents it
  in a vertical plane facing Robot B, and executes a circle ↔ figure-eight pattern with
  a perpendicular depth sinusoid. Includes a **time-optimal** (synchronized trapezoid)
  vs. naive comparison.
- **Robot B** — Franka Panda (7-DoF) with a wrist RGB-D camera: tracks the object using
  **vision only** (HSV + depth → Kalman with latency compensation → PBVS control with
  damped-least-squares + null-space redundancy resolution). No shared state — the only
  channel between the arms is the object's appearance in Robot B's camera.

## Run

```bash
cd dualarm_solution
pip install -r requirements.txt
cd src
python run_demo.py        # runs naive + time-optimal pickup, then the tracking demo
python make_plots.py      # result figures
python make_flowchart.py  # appendix flowchart
```

Outputs are written to `dualarm_solution/outputs/`:

| file | contents |
|---|---|
| `demo.mp4` | third-person view with the wrist-camera inset |
| `metrics.json` | pickup time/energy, pattern periods, occlusion window |
| `fig_pickup_comparison.png` | joint-speed, cumulative energy, time/energy bars |
| `fig_pattern_tracking.png` | object path, perpendicular sinusoid, stand-off |
| `fig_tracking_error.png` | camera-frame tracking error + detection availability |
| `fig_robotB_joints.png` | Panda joint positions/velocities within limits |
| `fig_flowchart.png` | process blocks + information flow (decentralization boundary) |

## Verified results (reproduced in this environment)

| | task time [s] | energy [J] |
|---|---|---|
| Naive (quintic, 4 s/segment) | 16.75 | 57.9 |
| Time-optimal (sync. trapezoid) | 4.21 | 59.2 |

Pattern periods: circle **1.57 s**, figure-eight **2.82 s** (fastest traversal within
UR5 joint limits). Tracking: ~93 % detection availability (all misses are the
deliberate 0.9 s occlusion), mean camera-frame servo error ~30 mm, immediate
re-acquisition after occlusion.

See [`report.md`](report.md) for the full write-up, and the repository root README for
how this relates to the CoppeliaSim variant in `robotics_project/`.

## Source map

| file | contents |
|---|---|
| `src/config.py` | all tunable parameters |
| `src/ur5_model.py` | self-contained UR5 URDF generator (no external meshes) |
| `src/world.py` | scene construction, joint maps, IK helper |
| `src/trajectory.py` | trapezoid/quintic scalings, min-time solver, patterns, bisection time-scaling |
| `src/perception.py` | camera model, HSV+depth detection, Kalman filter |
| `src/servo.py` | PBVS + DLS + null-space controller for the Franka |
| `src/run_demo.py` | orchestration, logging, video |
| `src/make_plots.py`, `src/make_flowchart.py` | figures |
