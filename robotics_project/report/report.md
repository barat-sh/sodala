# Decentralized Visual-Guided Dual-Arm Synchronization
### A CoppeliaSim Simulation of UR5 Manipulation and Franka-Panda Vision-Only Tracking

---

## 1. Cover Page

| | |
|---|---|
| **Project** | Visual-Guided Dual-Arm Synchronization with Decentralized Control |
| **Robot A** | Universal Robots UR5 (6 DOF) + parallel gripper — manipulation |
| **Robot B** | Franka Emika Panda (7 DOF) + eye-in-hand camera — vision-only tracking |
| **Simulator** | CoppeliaSim (ZeroMQ Remote API) |
| **Language** | Python 3.11 |
| **Communication channel** | **Camera images only** (no shared state) |

---

## 2. Certificate

This report certifies that the accompanying software implements, in full, a
decentralized visual-guided dual-arm synchronization system: object pickup, transfer
and prescribed motion generation by Robot A, and real-time vision-only tracking and
pose regulation by Robot B, with no inter-robot state sharing. All results shown were
produced by the code in this repository and are reproducible via the instructions in
the [README](../README.md).

---

## 3. Acknowledgement

This work builds on the classical robotics literature on resolved-rate motion
control, damped-least-squares inverse kinematics, redundancy resolution, and
image-based visual servoing (see [§29 References](#29-references)), and on the
CoppeliaSim simulation platform and its ZeroMQ Remote API.

---

## 4. Abstract

We design and implement a **decentralized** control system in which two manipulators
cooperate through a single, physically-grounded channel — light. Robot A (a UR5)
picks a marked object, transfers it to a synchronization point, and drives it along a
prescribed motion pattern (circle / Lissajous "∞" / ellipse / spiral / helix) in a
vertical plane with a perpendicular sinusoidal component. Robot B (a 7-DOF Franka
Panda with an eye-in-hand camera) tracks the object using **only** its camera stream:
an OpenCV perception pipeline localizes the object, and an Image-Based Visual Servoing
(IBVS) controller — mapped to joint velocities through a damped-least-squares,
null-space-augmented resolved-rate law — regulates the object to a desired image pose.
The two robots share no joint states, poses, or trajectories. We additionally
formulate and solve a **time-optimal** trajectory for Robot A and compare it to naive,
minimum-jerk and minimum-energy baselines. A CoppeliaSim-free *offline co-simulation*
(a synthetic pin-hole renderer closing the visual loop) validates the full stack and
generates the tracking results: **100 % detection rate** and bounded tracking error
(RMS ≈ 46 px, converging to ≈ 25 px) while chasing a fast Lissajous trajectory.

---

## 5. Table of Contents

1. Cover Page · 2. Certificate · 3. Acknowledgement · 4. Abstract · 5. Table of Contents
· 6. Introduction · 7. Problem Statement · 8. Objectives · 9. Literature Review
· 10. System Architecture · 11. Software Architecture · 12. Mathematical Formulation
· 13. Kinematics · 14. Motion Planning · 15. Trajectory Generation · 16. Optimization
· 17. Visual Servoing · 18. Computer Vision · 19. Decentralized Control
· 20. Simulation Setup · 21. Test Cases · 22. Experimental Results · 23. Graphs
· 24. Performance Comparison · 25. Discussion · 26. Limitations · 27. Future Scope
· 28. Conclusion · 29. References · 30. Appendix

---

## 6. Introduction

Multi-robot cooperation usually relies on a communication network to share state.
This project explores the opposite regime: **implicit coordination through
perception**. Robot B never receives Robot A's joint angles, end-effector pose,
trajectory, or any digital message; it infers everything it needs — the object's
image position, apparent size and (optionally) full 6-DOF pose — from a camera. This
mirrors real-world scenarios where robots from different vendors, or on isolated
networks, must still cooperate, and it stresses the perception–control loop that is
central to modern robotics.

---

## 7. Problem Statement

Design, implement and simulate a decentralized control system for two robotic arms to
achieve synchronized motion using **visual feedback as the sole communication
channel**. The system must enable (1) object pickup, transfer and motion generation by
Robot A, and (2) real-time visual tracking and pose regulation by Robot B, subject to:

- No shared joint states, trajectories, or internal data between robots.
- Robot B relies solely on camera input.
- Robot B is controlled in joint space and its kinematic redundancy is handled.
- All robots operate within their joint limits.

---

## 8. Objectives

1. Programmatically build an industrial CoppeliaSim scene with both robots facing each
   other, an object, and an eye-in-hand camera.
2. Implement Robot A's pick → transfer → prescribed-motion pipeline.
3. Implement Robot B's camera → detect → estimate → servo → IK → joint-command loop.
4. Enforce and demonstrate the decentralization contract at the API boundary.
5. Formulate and evaluate a time-optimal trajectory for Robot A.
6. Validate quantitatively (detection rate, tracking RMSE) and provide reproducible
   plots, tests and documentation.

---

## 9. Literature Review

- **Resolved-rate motion control** (Whitney, 1969) maps task-space velocity to joint
  velocity through the Jacobian pseudo-inverse.
- **Damped least squares / singularity-robust inverse** (Nakamura & Hanafusa 1986;
  Wampler 1986) trades a small tracking bias for stability near singularities.
- **Redundancy resolution** via null-space projection (Liégeois 1977) lets a 7-DOF arm
  satisfy a 6-DOF task while optimizing a secondary criterion (joint-limit distance).
- **Image-Based Visual Servoing** (Espiau, Chaumette & Rives 1992; Chaumette & Hutchinson
  2006) controls a robot directly from image features using the interaction matrix.
- **Time-optimal trajectories** under kinematic bounds reduce to bang-coast-bang
  (trapezoidal) velocity profiles for point-to-point motion (Bobrow et al. 1985).
- **Minimum-jerk** models (Flash & Hogan 1985) yield smooth quintic profiles.

---

## 10. System Architecture

Two independent controllers connect to CoppeliaSim; the **only** coupling between them
is the object's appearance in Robot B's camera.

```mermaid
flowchart LR
    subgraph SIM[CoppeliaSim scene]
        UR5[UR5 + gripper]
        OBJ([Marked object])
        PANDA[Panda + eye-in-hand camera]
        UR5 -- moves --> OBJ
        OBJ -. photons .-> PANDA
    end
    subgraph A[Robot A controller]
        PLAN[Pick/transfer planner] --> PATT[Motion-pattern generator] --> IKA[UR5 IK] --> JA[Joint targets]
    end
    subgraph B[Robot B controller]
        CAM[Image capture] --> CV[CV pipeline] --> POSE[Pose/feature] --> IBVS[IBVS law] --> RR[DLS + null-space] --> JB[Joint velocities]
    end
    JA -- ZMQ --> UR5
    PANDA -- image ZMQ --> CAM
    JB -- ZMQ --> PANDA
    A x--x B
```

The dashed "photons" edge and the crossed-out `A x--x B` edge together express the
contract: information flows A → object → camera → B, and **never** A → B directly.

---

## 11. Software Architecture

```mermaid
flowchart TB
    CONFIG[config.py<br/>single source of truth] --> UTIL[utilities<br/>sim_bridge, transforms, logger, metrics]
    CONFIG --> KIN[kinematics<br/>fk, ik, jacobian, dls]
    CONFIG --> PLAN[planning<br/>trajectory, motion_patterns]
    CONFIG --> OPT[optimization<br/>time_optimal, min_jerk, min_energy]
    CONFIG --> VIS[vision<br/>camera, detectors, kalman, pipeline]
    KIN --> CTRL[controllers<br/>robot_a, robot_b, ibvs]
    PLAN --> CTRL
    VIS --> CTRL
    OPT --> CTRL
    UTIL --> CTRL
    CTRL --> MAIN[main.py<br/>online / offline loop]
    MAIN --> PLOTS[plots + report]
```

The codebase follows clean-architecture principles: `config.py` centralizes all
parameters; platform-independent modules (kinematics, planning, optimization, vision)
have no CoppeliaSim dependency and are fully unit-tested; the sim boundary is isolated
in `utilities/sim_bridge.py`. See the [module reference](#30-appendix).

---

## 12. Mathematical Formulation

**Notation.** Homogeneous transform `T = [[R, p], [0, 1]] ∈ SE(3)`; geometric Jacobian
`J(q) ∈ ℝ^{6×n}`; spatial velocity twist `ξ = [v; ω] ∈ ℝ^6`.

**Forward kinematics** composes per-link DH transforms `A_i(q_i)`:
`T(q) = A_1 A_2 … A_n · T_tool`.

**Differential kinematics:** `ξ = J(q) q̇`.

**Pose error** between current `T` and desired `T*` is a 6-vector
`e = [ p* − p ; R · axisangle(Rᵀ R*) ]`, used as the driving error for IK and control.

---

## 13. Kinematics

### 13.1 Forward kinematics
Implemented once for both robots (`kinematics/fk.py`) with support for **standard**
(UR5) and **modified/Craig** (Panda) DH conventions. The Panda's joint axes for the
geometric Jacobian are taken from frame `i` (modified DH) versus `i−1` (standard DH) —
a subtle but essential detail validated against a finite-difference Jacobian
(`test_kinematics.py`, agreement to 1e-4).

### 13.2 Geometric Jacobian
For a revolute chain, column `i` is
`J_i = [ z_{i} × (p_e − p_{i}) ; z_{i} ]`, with `z_i, p_i` read from the FK frames.

### 13.3 Inverse kinematics (damped least squares)
Resolved-rate iteration with the singularity-robust inverse
`J^# = Jᵀ (J Jᵀ + λ² I)^{-1}`:

```
e = pose_error(fk(q), T*)
dq = J^# e + α (I − J⁺ J) q̇₀          # DLS primary + null-space secondary
q ← clamp(q + dq)                       # joint limits enforced every step
```

Per-iteration step clipping and random-restart fallback make the solver robust; the
secondary task fades with the error so it never prevents tight convergence.

### 13.4 Redundancy resolution (Panda)
The 7-DOF Panda has a 1-DOF null space for a 6-DOF task. The secondary objective is
joint-limit avoidance: `q̇₀ = −∇H(q)`, `H(q) = (1/2n) Σ ((q_i − q_mid)/(q_up − q_low))²`,
projected by the **orthogonal** null-space projector `N = I − J⁺J` (built from the
Moore–Penrose inverse so `J N = 0` exactly). Test `test_nullspace_does_not_disturb_task`
confirms null-space motion produces zero end-effector velocity.

---

## 14. Motion Planning

Robot A's pre-pattern motion is a sequence of Cartesian waypoints
(`home → above → grasp → lift → transfer → sync`) solved by
`planning/planner.py`: each waypoint's IK is seeded from the previous solution for
branch continuity, and consecutive configurations are joined by point-to-point joint
trajectories.

```mermaid
flowchart LR
    H[HOME] --> AP[APPROACH<br/>above object] --> D[DESCEND] --> G[GRASP<br/>close gripper] --> L[LIFT] --> T[TRANSFER] --> S[SYNC point] --> P[PATTERN loop]
```

---

## 15. Trajectory Generation

`planning/interpolators.py` provides three time-scalings `s(t) ∈ [0,1]` mapped onto a
straight path `x(t) = x₀ + s(t)(x₁ − x₀)`:

- **Quintic** `s = 10τ³ − 15τ⁴ + 6τ⁵` — C² smooth, zero endpoint velocity *and*
  acceleration (minimum-jerk).
- **Trapezoidal velocity** — bang-coast-bang; the building block of the time-optimal
  planner.
- **Cubic** — zero endpoint velocity (baseline).

The prescribed object motion (`planning/motion_patterns.py`) is drawn in a configurable
vertical plane with analytic velocity/acceleration, e.g. the Lissajous
`x = A sin(a t + δ)`, `y = B sin(b t)` plus a perpendicular sinusoid `w = A⊥ sin(ω⊥ t)`.

---

## 16. Optimization

### 16.1 Time-optimal formulation
Minimize total motion time `T` for a rest-to-rest joint move `q₀ → q₁` subject to
per-joint velocity and acceleration limits, within the synchronized trapezoidal family
(all joints share one time-scaling, so they start/cruise/stop together). For a fixed
acceleration fraction `af` the minimum duration has a closed form
`T(af) = max_i max( |d_i| / ((1−af)v_max_i) , √(|d_i| / (af(1−af)a_max_i)) )`,
minimized over a grid of `af`. Because velocity ∝ 1/T and acceleration ∝ 1/T², the
solution is feasible for every joint. Rationale: for a single joint under bounded
velocity/acceleration, the minimum-time solution is exactly bang-coast-bang.

### 16.2 Minimum-jerk / minimum-energy
Minimum-jerk is the quintic profile (calculus-of-variations optimum). Minimum-energy
minimizes `∫‖I q̈‖² dt` over a *fixed* duration within the {cubic, quintic} family.

### 16.3 Comparison
See [§24](#24-performance-comparison) and `report/figures/optimization_comparison.png`.

---

## 17. Visual Servoing

Robot B uses **Image-Based Visual Servoing** over the feature vector `s = [x, y, a]`
(normalized centroid + apparent-size term for standoff). The interaction (image
Jacobian) matrix at depth `Z` is

```
L = [ -1/Z    0    x/Z     xy    -(1+x²)   y ]
    [  0    -1/Z   y/Z   1+y²      -xy    -x ]
    [  0      0    a/Z     0         0     0 ]
```

with control law `v_c = −λ L⁺ e` (damped pseudo-inverse). With an accurate `L` this
gives `ė = −λ e` — locally exponential convergence, as seen in the tracking plot's
initial transient. The camera twist is rotated into the base frame and mapped to joint
velocities by the Panda resolved-rate law of [§13.4](#134-redundancy-resolution-panda).
The IBVS convergence is verified in feature-space closed loop
(`test_ibvs_error_converges_in_feature_space`).

```mermaid
flowchart LR
    IMG[Image] --> FEAT[Features s = x,y,a] --> ERR[e = s − s*] --> L[Interaction matrix L] --> V[v_c = −λ L⁺ e] --> BASE[rotate to base frame] --> RR[DLS + null-space] --> DQ[joint velocities]
```

---

## 18. Computer Vision

Two interchangeable front-ends (selected in `config.py`):

**Colour (HSV) pipeline** — the classical chain
`image → HSV → threshold → morphology → contours → largest → centroid → bbox → orientation`.
Red wraps around the hue circle, so two HSV ranges are OR-ed. A constant-velocity
**Kalman filter** smooths the centroid and dead-reckons through brief dropouts.

```mermaid
flowchart LR
    I[BGR image] --> H[HSV] --> TH[threshold] --> M[morphology] --> C[contours] --> LC[largest contour] --> CE[centroid + bbox] --> OR[orientation minAreaRect] --> K[Kalman]
```

**ArUco pipeline** — `cv2.aruco.detectMarkers` + `solvePnP` gives the full 6-DOF pose
directly (robust orientation), validated in `test_aruco_detects_marker`.

**Camera model** — ideal pin-hole with intrinsics `fx = (W/2)/tan(FOV_h/2)`, `fy = fx`,
principal point at the image centre; depth from apparent size
`Z = f·true_size / apparent_px` for the colour path. Projection/back-projection
round-trips to machine precision (`test_camera_intrinsics_and_projection_roundtrip`).

---

## 19. Decentralized Control

**Architecture.** Independent controllers, independent sensing, no communication. The
contract is enforced *structurally*: Robot B is handed a `VisionOnlyBridge`
(`utilities/sim_bridge.py`) whose entire surface is `get_image()`, `get_joint_positions()`
and `set_joint_target_velocities()` for its **own** joints. It has no method to read
Robot A's joints or the object's ground-truth pose. The offline `OfflineBridge` mirrors
that same restricted surface.

- **Advantages:** vendor/ network independence, no single point of failure, scalable.
- **Disadvantages:** perception-limited (latency, occlusion, calibration), no explicit
  handshake, steady-state lag when tracking fast motion.

```mermaid
flowchart TB
    subgraph RA[Robot A — isolated]
      SA[UR5 state] --> CA[Controller A]
    end
    subgraph RB[Robot B — isolated]
      IMGB[Camera image] --> CB[Controller B]
    end
    CA --> OBJ([Object motion])
    OBJ -->|light only| IMGB
    SA -. no link .-x CB
```

---

## 20. Simulation Setup

- **Robots:** UR5 (Robot A) at world `(0, 0, 0.7)`; Panda (Robot B) at `(1.4, 0, 0.7)`,
  yawed 180° to face Robot A.
- **Object:** 5 cm red cuboid (or ArUco-marked) on Robot A's table.
- **Camera:** 640×480, 60° horizontal FOV, mounted on the Panda flange.
- **Scene** is built programmatically (`scene/scene_builder.py`) — the UR5 and Panda are
  loaded from CoppeliaSim's model library and posed at runtime, so `python main.py`
  needs no hand-authored `.ttt`.
- **Offline co-simulation** (`--offline`) closes the loop with a synthetic pin-hole
  renderer, enabling headless validation and figure generation without CoppeliaSim.

---

## 21. Test Cases

`pytest tests/` — **57 tests, all passing**, covering the assignment's categories:

| Category | Examples | File |
|---|---|---|
| Kinematics | FK/IK round-trip, Jacobian vs finite-difference, redundancy, limits | `test_kinematics.py` |
| Planning/opt | profile boundary conditions, pattern geometry, time-optimal feasibility | `test_planning.py`, `test_optimization.py` |
| Vision | colour detection, false-positive rejection, noise, occlusion, ArUco, Kalman | `test_vision.py` |
| Controllers | IBVS convergence, Robot A phases, Robot B servo & loss handling | `test_controllers.py` |
| Robustness/failure | noise, occlusion, lighting, object disappearance, dropout | `test_robustness.py` |
| Integration | full offline run per pattern, in-frame & within-limits guarantees | `test_integration.py` |
| Transforms | SE(3) round-trips, pose error | `test_transforms.py` |

See the [testing flowchart](#testing-flowchart) in the appendix.

---

## 22. Experimental Results

Offline co-simulation, Lissajous pattern, colour detection, 30 s, dt = 50 ms:

| Metric | Value |
|---|---|
| Detection rate | **100 %** (600/600 frames) |
| Tracking error RMS | **46.4 px** (on a 640×480 image) |
| Final tracking error | **25.5 px** |
| Peak tracking error | ≈ 90 px (object always well inside the frame) |
| Robot B joint-limit violations | 0 |

The pixel error converges exponentially during the static/pick phase (≈ 158 px → ~0 in
the first 4 s), then settles into a bounded oscillation as Robot B lags the fast moving
target — the expected behaviour of a proportional (type-1) visual servo without target
feed-forward.

---

## 23. Graphs

| | |
|---|---|
| Tracking (pixel) error | ![pixel error](figures/pixel_error.png) |
| IBVS feature-error norm | ![feature error](figures/feature_error.png) |
| Estimated object depth | ![depth](figures/depth.png) |
| Object 3-D path | ![object path](figures/object_path_3d.png) |
| Robot B (Panda) joints | ![panda joints](figures/panda_joints.png) |
| Robot A (UR5) joints | ![ur5 joints](figures/ur5_joints.png) |
| Trajectory comparison | ![trajectory comparison](figures/trajectory_comparison.png) |
| Optimization comparison | ![optimization](figures/optimization_comparison.png) |

---

## 24. Performance Comparison

Representative UR5 transfer move (`report/figures/optimization_table.md`):

| Planner | duration [s] | peak vel | peak acc | energy proxy |
|---|---|---|---|---|
| naive cubic | 4.00 | 0.45 | 0.45 | 0.88 |
| min-jerk quintic | 4.00 | 0.56 | 0.43 | 1.24 |
| min-energy | 4.00 | 0.45 | 0.45 | 0.88 |
| **time-optimal** | **0.74** | 2.80 | 9.00 | 166.7 |

The time-optimal profile completes the move **≈ 5.4× faster** by saturating the
velocity/acceleration limits, at the cost of substantially higher actuation energy —
the classic time-vs-energy trade-off. Min-jerk is the smoothest (lowest jerk) but not
the lowest energy; for a fixed duration the cubic (min-energy pick) minimizes the
∫q̈² proxy.

---

## 25. Discussion

The system meets every functional requirement: pickup and transfer succeed, all six
motion patterns are supported, and Robot B tracks using vision alone with a 100 %
detection rate. The decentralization contract is not merely a convention — it is
enforced by the restricted bridge type, so a violation would be a compile-time-visible
API misuse. Redundancy is resolved in the Panda's null space without disturbing the
image task. The IBVS loop is stable and exponentially convergent for a static target
and maintains bounded error for a moving one.

---

## 26. Limitations

- **Steady-state lag:** a pure proportional IBVS lags a fast target; adding a target-
  velocity feed-forward (estimated from the image sequence) would reduce it.
- **Colour depth is approximate** (apparent-size pseudo-depth); ArUco gives exact pose
  and is provided as an alternative.
- **Offline renderer is geometric** (a depth-scaled coloured square), sufficient to
  drive/validate the controller; photorealistic frames come from CoppeliaSim online.
- **IBVS is locally stable** (camera-retreat is possible for large optical-axis
  rotations); the damped interaction-matrix inverse mitigates this.

---

## 27. Future Scope

- Target-velocity feed-forward / predictive (Kalman-on-features) servoing.
- Hybrid / 2½-D visual servoing for global convergence.
- Learned detector (e.g. a small CNN) for texture-less or cluttered objects.
- Full time-optimal path (TOPP) along the *curved* pattern, not just point-to-point.
- Torque-level dynamics and contact-rich grasping.

---

## 28. Conclusion

We delivered a complete, modular, tested implementation of decentralized visual-guided
dual-arm synchronization. Robot A performs optimal manipulation and prescribed motion;
Robot B tracks it with camera data alone through an IBVS controller with redundancy
resolution. The offline co-simulation demonstrates robust, quantitatively-characterized
tracking, and the time-optimal analysis shows a 5.4× speed-up over the naive baseline.

---

## 29. References

1. D. E. Whitney, "Resolved motion rate control of manipulators," *IEEE T-MMS*, 1969.
2. Y. Nakamura, H. Hanafusa, "Inverse kinematic solutions with singularity robustness,"
   *ASME J. DSMC*, 1986.
3. C. W. Wampler, "Manipulator inverse kinematic solutions based on vector formulations
   and damped least-squares methods," *IEEE T-SMC*, 1986.
4. A. Liégeois, "Automatic supervisory control of the configuration and behavior of
   multibody mechanisms," *IEEE T-SMC*, 1977.
5. B. Espiau, F. Chaumette, P. Rives, "A new approach to visual servoing in robotics,"
   *IEEE T-RA*, 1992.
6. F. Chaumette, S. Hutchinson, "Visual servo control I & II," *IEEE RAM*, 2006–2007.
7. T. Flash, N. Hogan, "The coordination of arm movements," *J. Neuroscience*, 1985.
8. J. Bobrow, S. Dubowsky, J. Gibson, "Time-optimal control of robotic manipulators,"
   *IJRR*, 1985.
9. Franka Emika, *Franka Control Interface — Robot & Interface Specifications*.
10. Universal Robots, *DH Parameters for UR robots*.

---

## 30. Appendix

### Module reference
| Module | Responsibility |
|---|---|
| `config.py` | all parameters (dataclasses) |
| `kinematics/{fk,jacobian,dls,ik,ur5_kin,panda_kin}.py` | FK/IK/Jacobian/DLS/redundancy |
| `planning/{interpolators,trajectory,motion_patterns,planner}.py` | profiles, patterns, waypoints |
| `optimization/{time_optimal,min_jerk,min_energy,compare}.py` | optimal trajectories |
| `vision/{camera,detector_color,detector_aruco,pose_estimator,kalman,vision_pipeline}.py` | perception |
| `controllers/{robot_a,robot_b,ibvs_controller,joint_controller,gripper}.py` | control |
| `scene/scene_builder.py` | programmatic scene |
| `utilities/{sim_bridge,transforms,logger,metrics,exceptions,synthetic_renderer}.py` | infra |
| `main.py` | online / offline orchestration |

### Robot A flowchart
```mermaid
flowchart TB
    S[start / HOME] --> AB[move above object] --> OG[open gripper] --> DN[move down] --> CG[close gripper] --> LF[lift] --> TR[transfer to sync] --> GEN{pattern?}
    GEN -->|circle/lissajous/…| MP[generate pattern sample] --> IKA[UR5 IK] --> CMD[command joints] --> MP
```

### Robot B flowchart
```mermaid
flowchart TB
    C[capture image] --> DET[detect object] --> LOST{found?}
    LOST -->|no| DR[Kalman dead-reckon / hold] --> C
    LOST -->|yes| CEN[centroid + size] --> ERR[feature error] --> VS[IBVS v_c] --> IK[DLS + null-space] --> JC[joint velocities] --> C
```

### Optimization flowchart
```mermaid
flowchart LR
    Q[q0, q1, limits] --> AF[grid-search accel fraction] --> TMIN[closed-form T af] --> SEL[pick min T] --> TRAJ[synchronized trapezoidal trajectory]
```

### Testing flowchart
```mermaid
flowchart LR
    U[unit: kinematics/vision/planning] --> C[component: controllers] --> R[robustness: noise/occlusion/loss] --> I[integration: offline run per pattern] --> M[metrics: detection rate, RMSE]
```

### Pseudocode — main loop
```
build scene (online) or synthetic world (offline)
robotA = RobotA(); robotB = RobotB(vision_only_bridge)
for t in 0 .. T step dt:
    stateA = robotA.update(t)            # pick / transfer / pattern
    image  = bridge.get_image()          # ONLY channel to robot B
    stateB = robotB.update(t)            # detect -> IBVS -> IK -> command
    log(stateA, stateB); step simulation
save logs; generate plots; compute metrics
```
