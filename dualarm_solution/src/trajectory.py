"""Trajectory generation for Robot A.

Time-optimal formulation (joint-space, rest-to-rest, straight-line path):
  minimize T  s.t.  q(t)=q0+s(t)*dq,  |s_dot*dq_i|<=v_max, |s_ddot*dq_i|<=a_max
Solution: synchronized trapezoidal (bang-coast-bang) velocity profile with
T = max_i T_i*, where T_i* is each joint's individual minimum time. This is
the exact minimum-time solution for straight-line joint paths under
box velocity/acceleration constraints.

Baseline ("naive"): identical path, fixed slow duration per segment with a
minimum-jerk (quintic) time-scaling — a typical first, non-optimized
implementation.

Pattern time-scaling: the prescribed Cartesian pattern p(s), s in [0,1) is
traversed with period T. The joint trajectory q(s) is obtained by IK; we
find the minimal T such that max|dq/dt| <= v_max and max|d2q/dt2| <= a_max
via bisection on T (path-preserving time scaling).
"""
import numpy as np


# ---------------- time scaling profiles ----------------

def quintic_s(t, T):
    """Minimum-jerk scaling s(t): 0->1, zero vel/acc at ends."""
    x = np.clip(t / T, 0.0, 1.0)
    return 10 * x**3 - 15 * x**4 + 6 * x**5


def trapezoid_min_time(dq, vmax, amax):
    """Minimum time for the slowest joint under trapezoidal profile."""
    T = 0.0
    for d in np.abs(dq):
        if d < 1e-9:
            continue
        if d >= vmax**2 / amax:                     # reaches cruise speed
            Ti = d / vmax + vmax / amax
        else:                                       # triangular profile
            Ti = 2.0 * np.sqrt(d / amax)
        T = max(T, Ti)
    return max(T, 1e-3)


def trapezoid_s(t, T, dqmax, vmax, amax):
    """Scaling s(t) in [0,1] for a trapezoid synchronized to duration T for
    the critical joint displacement dqmax."""
    if dqmax < 1e-9:
        return 1.0
    # solve cruise velocity vc for given T: dqmax = vc*T - vc^2/a
    a = amax
    disc = a**2 * T**2 - 4 * a * dqmax
    if disc < 0:   # triangular
        vc = a * T / 2.0
        ta = T / 2.0
    else:
        vc = (a * T - np.sqrt(disc)) / 2.0
        ta = vc / a
    t = np.clip(t, 0.0, T)
    if t < ta:
        d = 0.5 * a * t**2
    elif t < T - ta:
        d = 0.5 * a * ta**2 + vc * (t - ta)
    else:
        tr = T - t
        d = dqmax - 0.5 * a * tr**2
    return d / dqmax


class JointSegment:
    """Rest-to-rest joint-space segment with selectable time scaling."""

    def __init__(self, q0, q1, mode, vmax, amax, naive_T=4.0):
        self.q0, self.q1 = np.asarray(q0, float), np.asarray(q1, float)
        self.dq = self.q1 - self.q0
        self.mode = mode
        self.vmax, self.amax = vmax, amax
        if mode == "optimal":
            self.T = trapezoid_min_time(self.dq, vmax, amax)
        else:
            self.T = naive_T
        self.dqmax = np.max(np.abs(self.dq))

    def q(self, t):
        if self.mode == "optimal":
            s = trapezoid_s(t, self.T, self.dqmax, self.vmax, self.amax)
        else:
            s = quintic_s(t, self.T)
        return self.q0 + s * self.dq


class SegmentPlayer:
    """Plays a list of (segment, dwell_after) through time."""

    def __init__(self, segments, dwells=None):
        self.segs = segments
        self.dwells = dwells or [0.15] * len(segments)
        self.starts = []
        t = 0.0
        for s, d in zip(self.segs, self.dwells):
            self.starts.append(t)
            t += s.T + d
        self.total = t

    def q(self, t):
        for start, seg, d in zip(self.starts, self.segs, self.dwells):
            if t < start + seg.T:
                return seg.q(t - start), False
            if t < start + seg.T + d:
                return seg.q1, False
        return self.segs[-1].q1, True

    def seg_index(self, t):
        for i, (start, seg, d) in enumerate(zip(self.starts, self.segs, self.dwells)):
            if t < start + seg.T + d:
                return i
        return len(self.segs) - 1


# ---------------- Cartesian pattern ----------------

def pattern_point(phase_kind, s, center, cfg):
    """Point on pattern for normalized parameter s in [0,1).
    phase_kind: 'circle' | 'liss' | 'blend'. Returns (y, z) offsets."""
    if phase_kind == "circle":
        # start/end at (R, 0)
        return (cfg.CIRCLE_R * np.cos(2 * np.pi * s),
                cfg.CIRCLE_R * np.sin(2 * np.pi * s))
    if phase_kind == "liss":
        # figure-eight y=A sin(u), z=B sin(2u); starts/ends at (0,0)
        u = 2 * np.pi * s
        return (cfg.LISS_A * np.sin(u), cfg.LISS_B * np.sin(2 * u))
    raise ValueError(phase_kind)


def pattern_schedule(cfg, T_circle, T_liss):
    """Build list of (kind, duration, y0z0, y1z1) phases including blends."""
    phases = [("blend_in", 1.0)]          # center -> circle start (R,0)
    for _ in range(cfg.N_CIRCLE_CYCLES):
        phases.append(("circle", T_circle))
    phases.append(("blend_cl", cfg.BLEND_TIME))     # (R,0) -> (0,0)
    for _ in range(cfg.N_LISS_CYCLES):
        phases.append(("liss", T_liss))
    return phases


def pattern_pos(t, phases, cfg):
    """World position of the object at pattern time t (loops at end).
    Depth sinusoid runs on absolute pattern time."""
    total = sum(d for _, d in phases)
    tt = t % total
    for kind, dur in phases:
        if tt < dur:
            s = tt / dur
            if kind == "circle":
                y, z = pattern_point("circle", s, cfg.PATTERN_CENTER, cfg)
            elif kind == "liss":
                y, z = pattern_point("liss", s, cfg.PATTERN_CENTER, cfg)
            elif kind == "blend_in":  # center (0,0) -> circle start (R,0)
                a = 10 * s**3 - 15 * s**4 + 6 * s**5
                y = a * cfg.CIRCLE_R
                z = 0.0
            else:  # blend from circle end (R,0) to liss start (0,0), min-jerk
                a = 10 * s**3 - 15 * s**4 + 6 * s**5
                y = (1 - a) * cfg.CIRCLE_R
                z = 0.0
            break
        tt -= dur
    x = cfg.PLANE_X + cfg.DEPTH_AMP * np.sin(2 * np.pi * t / cfg.DEPTH_PERIOD)
    c = cfg.PATTERN_CENTER
    return np.array([x, c[1] + y, c[2] + z])


def min_period_for_shape(ik_fn, kind, cfg, vmax, amax, n=120,
                         T_lo=0.8, T_hi=12.0):
    """Bisection on period T so that IK joint traj respects vel/acc limits."""
    ss = np.linspace(0, 1, n, endpoint=False)

    # sample joint path once (geometry only), warm-started IK
    qs = []
    q_seed = None
    for s in ss:
        y, z = pattern_point(kind, s, cfg.PATTERN_CENTER, cfg)
        p = np.array([cfg.PLANE_X, cfg.PATTERN_CENTER[1] + y,
                      cfg.PATTERN_CENTER[2] + z])
        q_seed = ik_fn(p, q_seed)
        qs.append(q_seed)
    qs = np.array(qs)
    # wrap-around derivative (periodic)
    dq_ds = (np.roll(qs, -1, axis=0) - qs) * n          # dq/ds
    d2q_ds2 = (np.roll(dq_ds, -1, axis=0) - dq_ds) * n

    def feasible(T):
        v = np.max(np.abs(dq_ds)) / T
        a = np.max(np.abs(d2q_ds2)) / T**2
        return v <= vmax and a <= amax

    if not feasible(T_hi):
        return T_hi
    lo, hi = T_lo, T_hi
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if feasible(mid):
            hi = mid
        else:
            lo = mid
    return hi
