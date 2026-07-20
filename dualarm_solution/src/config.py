"""Global configuration for the dual-arm visual synchronization demo."""
import numpy as np

# ---------------- simulation ----------------
DT = 1.0 / 240.0          # physics timestep
CTRL_EVERY = 4            # Robot B servo loop: 60 Hz
CAM_EVERY = 8             # camera frame rate: 30 Hz
CAM_LATENCY_FRAMES = 2    # simulated perception latency (2 frames ~ 66 ms)

# ---------------- world layout ----------------
TABLE_H = 0.62
TABLE_SIZE = (0.6, 0.7)               # x, y half-extents doubled later
A_BASE = (-0.55, 0.0, TABLE_H)        # UR5 base (Robot A)
B_BASE = (0.55, 0.0, TABLE_H)         # Franka base (Robot B), faces A
CUBE_START = (-0.62, 0.30, TABLE_H + 0.025)
CUBE_HALF = 0.03

# ---------------- motion pattern (vertical plane facing Robot B) --------
PLANE_X = -0.05                        # x of vertical reference plane
PATTERN_CENTER = np.array([PLANE_X, 0.0, 1.02])
CIRCLE_R = 0.10
LISS_A, LISS_B = 0.13, 0.08            # figure-eight amplitudes (y, z)
DEPTH_AMP = 0.05                       # sinusoid perpendicular to plane (x)
DEPTH_PERIOD = 6.0
N_CIRCLE_CYCLES = 2
N_LISS_CYCLES = 2
BLEND_TIME = 1.2

# ---------------- Robot A limits (UR5, conservative) ----------------
A_VMAX = 2.5     # rad/s
A_AMAX = 6.0     # rad/s^2
NAIVE_SEG_TIME = 4.0   # naive baseline: fixed 4 s per segment

# ---------------- Robot B (Franka) ----------------
B_VMAX = 2.0
PANDA_MID = np.array([0.0, -0.5, 0.0, -2.4, 0.0, 0.57, 0.785])
KP_POS = 3.2          # PBVS proportional gains
KP_ORI = 2.5
DLS_LAMBDA = 0.05
NULLSPACE_K = 1.2
CAM_STANDOFF = 0.36   # desired distance camera -> object (m)

# ---------------- camera ----------------
CAM_W, CAM_H = 320, 240
CAM_FOV = 70.0
CAM_NEAR, CAM_FAR = 0.02, 4.0

# ---------------- events ----------------
OCCLUSION_WINDOW = (0.35, 0.60)   # fraction of pattern phase time, occluder up
