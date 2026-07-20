# Decentralized Visual-Guided Dual-Arm Synchronization (CoppeliaSim)

Two manipulators cooperate through **one channel only — the camera**. A **UR5**
(Robot A) picks a marked object, transfers it to a synchronization point, and drives
it along a prescribed motion pattern (circle / Lissajous "∞" / ellipse / spiral /
helix). A 7-DOF **Franka Panda** (Robot B) with an eye-in-hand camera tracks the object
using **only its image stream** — no shared joint states, poses, or trajectories —
via an Image-Based Visual Servoing (IBVS) controller with damped-least-squares,
null-space redundancy resolution.

> Full write-up: [`report/report.md`](report/report.md).

---

## Highlights

- ✅ **Decentralized by construction** — Robot B is given a *restricted* bridge exposing
  only image capture + its own joints; it *cannot* read Robot A's state.
- ✅ **Full stack** — kinematics (FK/IK/Jacobian/DLS), motion patterns, trajectory &
  time-optimal planning, OpenCV perception (HSV **and** ArUco), Kalman filtering, IBVS.
- ✅ **Runs with or without CoppeliaSim** — an offline synthetic co-simulation closes
  the visual loop in pure Python for headless validation and plotting.
- ✅ **57 passing tests** and reproducible result figures.

---

## Repository layout

```
robotics_project/
├── config.py                 # single source of truth (all parameters)
├── main.py                   # online (CoppeliaSim) + offline entry point
├── kinematics/               # fk, jacobian, dls, ik, ur5_kin, panda_kin
├── planning/                 # interpolators, trajectory, motion_patterns, planner
├── optimization/             # time_optimal, min_jerk, min_energy, compare
├── vision/                   # camera, detector_color, detector_aruco, kalman, pipeline
├── controllers/              # robot_a, robot_b, ibvs_controller, joint_controller, gripper
├── scene/                    # scene_builder (programmatic CoppeliaSim scene)
├── utilities/                # sim_bridge, transforms, logger, metrics, synthetic_renderer
├── plots/                    # figure generation
├── report/                   # technical report + figures + asset generator
├── tests/                    # pytest suite
└── videos/                   # recording guide
```

---

## Installation

```bash
cd robotics_project
python -m venv .venv && source .venv/bin/activate      # optional
pip install -r requirements.txt
```

`requirements.txt` pulls `numpy`, `scipy`, `matplotlib`, `opencv-contrib-python`
(for `cv2.aruco`), and `coppeliasim-zmqremoteapi-client`.

---

## Running

### Offline (no CoppeliaSim required — recommended first run)
Closes the visual-servoing loop with a synthetic pin-hole renderer, logs data and
generates all figures.

```bash
python main.py --offline                       # default Lissajous pattern
python main.py --offline --pattern circle --duration 25
python main.py --offline --detection aruco      # ArUco front-end
```

### Online (real CoppeliaSim)
1. Launch CoppeliaSim (the ZeroMQ Remote API server is enabled by default on port
   23000).
2. Start with an **empty scene** — the scene is built programmatically.
3. Run:

```bash
python main.py --online
```

The scene builder loads the UR5 and Panda from CoppeliaSim's model library, spawns the
tables/object/camera, and steps the simulation.

### Regenerate report figures & tables
```bash
python report/generate_report_assets.py
```

### Run the tests
```bash
pytest tests/ -q
```

---

## Configuration

Everything is in [`config.py`](config.py) — connection, robot/joint limits, object &
marker, camera resolution/FOV, HSV thresholds, detection mode, motion pattern &
amplitudes/frequencies, controller gains (λ, DLS damping, null-space gain), trajectory
& optimization limits, simulation timestep/duration, logging, and robustness/fault-
injection knobs. Change a field on `CONFIG`, or pass `--pattern` / `--detection` /
`--duration` on the command line.

---

## Expected output

```
logs/run_log.csv          # per-step time series
logs/run_summary.json     # metrics (detection rate, tracking RMSE, ...)
report/figures/*.png      # tracking error, feature error, depth, 3-D path,
                          # joint trajectories, optimization comparison
```

A typical offline Lissajous run reports **100 % detection** and **tracking RMS ≈ 46 px**
(converging to ≈ 25 px) — see [`report/figures/pixel_error.png`](report/figures/pixel_error.png).

---

## Troubleshooting / FAQ

- **`SimConnectionError` on `--online`** — CoppeliaSim isn't running or the ZMQ Remote
  API port differs; set `CONFIG.connection.port`. Use `--offline` to run without it.
- **`cv2.aruco` missing** — install `opencv-contrib-python` (not plain `opencv-python`).
- **Object never detected online** — check the object colour vs `VisionConfig.hsv_*`
  thresholds and that the Panda's home config points the camera at the workspace.
- **Model load fails online** — verify the UR5 / Panda `.ttm` paths under CoppeliaSim's
  `models/robots/non-mobile/` match `config.py`.
- **Headless plotting** — matplotlib uses the `Agg` backend automatically.

---

## Decentralization contract (why it's real)

Robot B is constructed with a `VisionOnlyBridge` (or the offline `OfflineBridge`) whose
*entire* public surface is `get_image()`, `get_joint_positions()` and
`set_joint_target_velocities()` for its own joints. There is no method to read Robot A's
joints, the object's ground-truth pose, or any shared variable — so the vision-only
requirement is enforced by the type, not by discipline.

---

## License

MIT — see [`LICENSE`](LICENSE).
