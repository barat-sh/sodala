# Visual-Guided Dual-Arm Synchronization with Decentralized Control

**Simulator:** PyBullet (headless, 240 Hz physics) · **Language:** Python 3
**Robot A:** UR5 (6-DoF, standard UR5 kinematic parameters) with suction end-effector
**Robot B:** Franka Emika Panda (7-DoF) with eye-in-hand RGB-D camera

---

## 1. Problem summary and architecture

Robot A picks a known object (a 6 cm red cube) from its table, presents it in a
vertical plane facing Robot B, and executes a repeating motion pattern: a
circle alternating with a Lissajous figure-eight in the plane, superimposed
with a sinusoidal motion perpendicular to the plane. Robot B must keep its
camera trained on the object at a fixed stand-off using **only visual
feedback** — the two controllers share no state; the only channel between them
is the object's appearance in Robot B's camera.

The full block diagram (process blocks and information flow) is given in the
appendix (`fig_flowchart.png`). The two control columns run on independent
clocks: Robot A is a feed-forward joint-position pipeline at 240 Hz; Robot B is
a perception–estimation–servo pipeline with a 30 Hz camera (with a simulated
2-frame ≈ 66 ms latency) and a 60 Hz joint-velocity servo.

Design choices made for realism and robustness:

- The camera is a simulated RGB-D sensor (like a wrist-mounted RealSense);
  object position is recovered from HSV segmentation + depth back-projection,
  not from simulator ground truth.
- Camera extrinsics come from Robot B's *own* forward kinematics (legitimate —
  a robot may know its own state); nothing about Robot A is used.
- Measurements are delayed by two camera frames before the estimator may use
  them, emulating real perception latency.
- A physical (visual) occluder panel is raised between the robots for 0.9 s
  mid-pattern to test occlusion handling.

## 2. Robot A: pickup and time-optimal motion

### 2.1 Task decomposition

Pickup is a five-waypoint joint-space task: home → pre-grasp → grasp → lift →
present. Waypoints are converted to joint space by damped, warm-seeded IK.
Grasping uses a suction-gripper abstraction: on contact, a rigid constraint is
created **at the measured relative pose** so no snap impulse is injected.

### 2.2 Time-optimal formulation

For each rest-to-rest segment with straight-line joint path
`q(t) = q0 + s(t)·Δq`, `s: [0,T] → [0,1]`, we solve

```
minimize    T
subject to  |ṡ(t) Δq_i| ≤ v_max,   |s̈(t) Δq_i| ≤ a_max,   i = 1…6
            s(0)=0, s(T)=1, ṡ(0)=ṡ(T)=0
```

For box velocity/acceleration bounds on a straight joint-space path, the exact
minimum-time solution is the **synchronized trapezoidal (bang–coast–bang)
profile**: each joint's individual minimum time is

```
T_i* = Δq_i / v_max + v_max / a_max     (if the cruise speed is reached)
T_i* = 2 √(Δq_i / a_max)                (triangular profile otherwise)
```

and the segment time is `T = max_i T_i*`, with all joints re-timed to finish
together (path-preserving). The **naive baseline** executes the *identical
path* with a fixed 4 s minimum-jerk (quintic) scaling per segment — a typical
un-optimized first implementation.

### 2.3 Pattern generation and time-scaled traversal

The pattern is defined geometrically in the vertical plane `x = −0.05 m`:

- circle: radius 0.10 m, 2 cycles;
- figure-eight: `y = A sin u, z = B sin 2u`, A = 0.13 m, B = 0.08 m, 2 cycles;
- min-jerk blend segments join the shapes (center → circle start → …);
- perpendicular depth sinusoid: amplitude 0.05 m, period 6 s, running
  continuously on pattern time.

Traversal speed is chosen **time-optimally by bisection time-scaling**: the
shape is sampled, mapped through IK to a periodic joint path `q(s)`, and the
smallest period `T` satisfying `max|dq/dt| ≤ v_max`, `max|d²q/dt²| ≤ a_max`
is found by bisection (40 iterations). Result: circle period **1.57 s**,
figure-eight period **2.82 s** — the fastest traversal that respects UR5
joint limits.

### 2.4 Results: time and energy vs naive baseline

Energy is measured in-simulation as `E = ∫ Σ_i |τ_i q̇_i| dt` using the applied
motor torques. See `fig_pickup_comparison.png`.

| | task time [s] | energy [J] |
|---|---|---|
| Naive (quintic, 4 s/segment) | **16.75** | 57.9 |
| Time-optimal (sync. trapezoid) | **4.21** | 59.2 |

The optimal profile completes the pickup **4.0× faster at essentially equal
mechanical energy** (+2.3 %): peak power is higher, but the duration shrinks
proportionally. The joint-speed plot shows the optimal profile riding the
velocity limit (bang–coast–bang) while the naive profile never exceeds ~20 %
of it.

## 3. Robot B: decentralized visual tracking

### 3.1 Perception

Each 30 Hz frame is segmented in HSV (two red hue bands); the largest blob's
centroid `(u,v)` and the median metric depth `Z` over the blob are
back-projected with the pinhole intrinsics to a 3-D point in the camera frame,
then to world via the hand–eye transform from Robot B's forward kinematics. A
half-cube depth correction compensates for the sensor seeing the object's
front face.

### 3.2 Estimation: latency compensation and occlusion coasting

A constant-velocity Kalman filter (state `[p, v] ∈ R⁶`) runs at camera rate.
Measurements are consumed only after the simulated 2-frame latency; the servo
then uses the **forward-predicted** state `p̂ + v̂·t_lat`, cancelling the
latency for smooth motion. On detection loss the filter coasts on its velocity
estimate; after 6 consecutive misses the velocity is zeroed and covariance is
inflated — the camera **holds pose near the last sighting instead of
diverging**, which guarantees the object re-enters the field of view on a
periodic pattern.

### 3.3 Control law: PBVS with redundancy resolution

The task is defined **in the camera frame**: the object should sit at
`m* = [0, 0, d]ᵀ` (d = 0.36 m stand-off) on the optical axis:

```
e_p = m̂_cam − m*                     (position error)
e_o = ẑ × (m̂_cam/‖m̂_cam‖)           (gaze-alignment error)
ξ_cam = [K_p e_p ; K_o e_o]          (commanded camera twist)
```

The twist is mapped to the hand (with the camera-mount lever arm), augmented
with a **velocity feed-forward** term `v̂` from the Kalman filter — the camera
moves *with* the target rather than lagging it, which keeps a fast target
(0.4 m/s on the circle) inside the FOV. Joint velocities for the 7-DoF arm are

```
q̇ = J⁺_λ ξ + (I − J⁺_λ J) k (q_nom − q)
```

with `J⁺_λ = Jᵀ(JJᵀ + λ²I)⁻¹` a **damped least-squares** inverse (singularity
robust) and the second term a **null-space projection** that exploits the
kinematic redundancy to stay near a nominal elbow configuration. Commands are
clamped to ±2 rad/s and a joint-limit guard zeroes any component pushing a
joint within 0.03 rad of its limit. `fig_robotB_joints.png` confirms all seven
joints stay strictly inside their limits and velocity bounds throughout.

### 3.4 Tracking results

From `fig_tracking_error.png` and `fig_pattern_tracking.png` (13.5 s run:
acquisition, 2 circle cycles, blend, 2 figure-eight cycles, occlusion event):

| metric | value |
|---|---|
| Detection availability | 378 / 405 frames (**93 %** — all 27 misses are the occluder) |
| Servo error (camera frame), mean / p95 | **30 mm / 46 mm** |
| Estimator vs. ground truth, mean | **32 mm** |
| Detections during 0.9 s occlusion | 0 / 27 (fully blocked) |
| Re-acquisition after occlusion | **first frame** (30/30 detections in the next second) |
| Stand-off regulation | 0.366 m mean vs 0.36 m desired |

During the occlusion the estimate error grows to ~0.3 m as the object
continues its figure-eight unseen; on panel removal the tracker snaps back
within a few control cycles (error spike at t ≈ 9.8 s in the plots). The y–z
path plot shows the estimated trajectory reproducing both the circle and the
figure-eight, and the perpendicular sinusoid is tracked in depth from the
RGB-D measurements alone.

## 4. Robustness

- **Latency:** all measurements are used 66 ms late; forward prediction in the
  filter cancels the phase lag (visible as clean sinusoid tracking in
  `fig_pattern_tracking.png`).
- **Occlusion:** a physical panel fully blanks detection for 0.9 s; bounded
  coasting prevents divergence and re-acquisition is immediate.
- **Motion discontinuities:** pattern transitions (circle ↔ figure-eight) use
  min-jerk blends, but the tracker also survives the *estimation*
  discontinuity at occlusion end — a 0.3 m instantaneous innovation — without
  instability, thanks to the DLS inverse and velocity clamping.
- **Singularities / joint limits:** damped least squares plus null-space
  centering plus a hard limit guard; verified in `fig_robotB_joints.png`.

## 5. Innovation highlights

1. **Velocity feed-forward from the vision filter** — turns pure pursuit into
   synchronized motion; reduced dropout rate from ~50 % to ~0 % (excluding
   the deliberate occlusion) on the fast circle.
2. **Bounded occlusion coasting** — coast, then hold-and-wait: exploits the
   periodicity of the task for guaranteed re-acquisition without any shared
   state.
3. **Bisection time-scaling for the pattern period** — the prescribed shapes
   are traversed at the provably fastest constant-scaling speed within joint
   limits, extending the time-optimality treatment beyond point-to-point
   motion.
4. **Zero-impulse grasping** — the suction constraint is created at the
   measured relative pose, eliminating attachment transients that would
   otherwise corrupt the energy comparison.

## 6. Reproducing

```
pip install pybullet opencv-python-headless numpy matplotlib
cd src
python3 run_demo.py        # runs naive + optimal demos, writes outputs/
python3 make_plots.py      # figures
python3 make_flowchart.py  # appendix flowchart
```

Outputs: `demo.mp4` (third-person view with wrist-camera inset),
`metrics.json`, `logs.npz`, four result figures, flowchart.

## Appendix A — Flowchart

See `fig_flowchart.png`: process blocks for both robots and the information
flow, with the decentralization boundary marked — the only information
crossing between the arms is the object's appearance in Robot B's camera.

## Appendix B — File map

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
