"""Full demo runner.

Phase 0  IK precomputation (kinematic, before dynamics)
Phase 1  Pickup executed twice: naive (slow quintic) vs time-optimal
         (synchronized trapezoid) -> time & energy comparison
Phase 2  Full demo (optimal): pickup -> presentation -> motion patterns
         (circle x2 -> blend -> figure-eight x2, + depth sinusoid) while
         Robot B visually tracks the object (PBVS, DLS + null space,
         Kalman latency compensation, occlusion coasting).
Outputs: metrics.json, logs.npz, demo video frames.
"""
import os
import json
import collections
import numpy as np
import pybullet as p
import cv2

import config as C
import world as W
import trajectory as T
import perception as P
import servo as S

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.path.join(HERE, "..", "outputs"))
os.makedirs(OUT, exist_ok=True)

ORN_DOWN = p.getQuaternionFromEuler([np.pi, 0, 0])
EE_ABOVE_CUBE = 0.06 + C.CUBE_HALF          # tool0 height above cube center
A_SEED = np.array([0.0, -1.2, 1.6, -1.97, -1.57, 0.0])


def a_waypoints(cfg=C):
    cube = np.array(C.CUBE_START)
    present_cube = C.PATTERN_CENTER.copy()      # present at pattern center
    wps = [
        np.array([-0.45, 0.15, 1.12]),                       # home
        cube + [0, 0, 0.20 + EE_ABOVE_CUBE],                 # pre-grasp
        cube + [0, 0, EE_ABOVE_CUBE + 0.002],                # grasp
        cube + [0, 0, 0.30 + EE_ABOVE_CUBE],                 # lift
        present_cube + [0, 0, EE_ABOVE_CUBE],                # present
    ]
    return wps


def precompute_ik(env):
    """Kinematic IK for waypoints and pattern periods (uses state resets,
    run BEFORE dynamics)."""
    robA, a_j, a_ee = env["robA"], env["a_joints"], env["a_ee"]

    qs, seed = [], A_SEED
    for wp in a_waypoints():
        q = W.ik_a(robA, a_ee, wp, ORN_DOWN, seed=seed, joints=a_j)
        qs.append(q)
        seed = q

    def ik_fn(cube_pos, q_seed):
        tgt = np.array(cube_pos) + [0, 0, EE_ABOVE_CUBE]
        return W.ik_a(robA, a_ee, tgt, ORN_DOWN,
                      seed=q_seed if q_seed is not None else qs[-1],
                      joints=a_j)

    Tc = T.min_period_for_shape(ik_fn, "circle", C, C.A_VMAX, C.A_AMAX)
    Tl = T.min_period_for_shape(ik_fn, "liss", C, C.A_VMAX, C.A_AMAX)

    W.set_arm(robA, a_j, qs[0])
    return qs, Tc, Tl


def grasp(env):
    """Suction-gripper abstraction: rigid constraint created at the MEASURED
    relative pose (zero snap impulse at attach)."""
    tip_pos, tip_orn = p.getLinkState(env["robA"], env["a_tip"])[4:6]
    cube_pos, cube_orn = p.getBasePositionAndOrientation(env["cube"])
    inv_p, inv_o = p.invertTransform(tip_pos, tip_orn)
    rel_p, rel_o = p.multiplyTransforms(inv_p, inv_o, cube_pos, cube_orn)
    cid = p.createConstraint(env["robA"], env["a_tip"], env["cube"], -1,
                             p.JOINT_FIXED, [0, 0, 0],
                             parentFramePosition=list(rel_p),
                             childFramePosition=[0, 0, 0],
                             parentFrameOrientation=list(rel_o))
    p.changeConstraint(cid, maxForce=400)
    return cid


def run_pickup(mode, record=None):
    """Runs a fresh world through the pickup sequence. Returns metrics."""
    p.resetSimulation()
    env = W.build_world()
    qs, Tc, Tl = precompute_ik(env)
    robA, a_j = env["robA"], env["a_joints"]
    W.set_arm(robA, a_j, qs[0])
    # B parked
    for j, v in zip(env["b_arm"], C.PANDA_MID):
        p.resetJointState(env["robB"], j, v)
    W.position_control(env["robB"], env["b_arm"], C.PANDA_MID, force=87)

    segs = [T.JointSegment(qs[i], qs[i + 1], mode, C.A_VMAX, C.A_AMAX,
                           C.NAIVE_SEG_TIME) for i in range(len(qs) - 1)]
    player = T.SegmentPlayer(segs, dwells=[0.15, 0.15, 0.30, 0.15, 0.3])

    t, energy, cid = 0.0, 0.0, None
    log_t, log_v, log_pwr = [], [], []
    done = False
    while not done:
        q_tgt, done = player.q(t)
        W.position_control(robA, a_j, q_tgt)
        # attach after grasp segment (index 1) fully finished + dwell
        if cid is None and player.seg_index(t) >= 2:
            cid = grasp(env)
        p.stepSimulation()
        st = [p.getJointState(robA, j) for j in a_j]
        dq = np.array([s[1] for s in st])
        tau = np.array([s[3] for s in st])
        pwr = float(np.sum(np.abs(tau * dq)))
        energy += pwr * C.DT
        log_t.append(t); log_v.append(dq); log_pwr.append(pwr)
        t += C.DT
    return dict(time=player.total, energy=energy,
                t=np.array(log_t), vel=np.array(log_v),
                pwr=np.array(log_pwr), env=env, qs=qs, Tc=Tc, Tl=Tl)


def third_person(inset=None):
    V = p.computeViewMatrix([0.05, -1.85, 1.5], [0.0, 0.0, 0.85], [0, 0, 1])
    Pm = p.computeProjectionMatrixFOV(55, 640 / 400, 0.05, 6)
    _, _, rgb, _, _ = p.getCameraImage(640, 400, V, Pm,
                                       renderer=p.ER_TINY_RENDERER,
                                       flags=p.ER_NO_SEGMENTATION_MASK)
    img = np.reshape(rgb, (400, 640, 4))[:, :, :3].astype(np.uint8)
    if inset is not None:
        small = cv2.resize(inset, (192, 144))
        cv2.rectangle(small, (0, 0), (191, 143), (255, 255, 255), 2)
        img[8:152, 640 - 200:640 - 8] = small
    return img


def run_full_demo():
    """Optimal pickup + patterns + visual tracking, with video and logs."""
    res = run_pickup("optimal")
    env, qs, Tc, Tl = res["env"], res["qs"], res["Tc"], res["Tl"]
    robA, a_j, a_ee = env["robA"], env["a_joints"], env["a_ee"]
    robB, b_arm, b_hand = env["robB"], env["b_arm"], env["b_hand"]
    servo = S.PandaServo(robB, b_arm, b_hand)

    phases = T.pattern_schedule(C, Tc, Tl)
    total_pattern = sum(d for _, d in phases)
    settle, t_end = 2.5, 2.5 + total_pattern
    t_liss0 = settle + sum(d for k, d in phases if k != 'liss')
    occ_t0 = t_liss0 + Tl * 0.35
    occ_t1 = occ_t0 + 0.9

    cam_dt = C.CAM_EVERY * C.DT
    kf = P.KalmanCV(cam_dt)
    meas_queue = collections.deque()
    last_rgb = None

    vw = cv2.VideoWriter(os.path.join(OUT, "demo.mp4"),
                         cv2.VideoWriter_fourcc(*"mp4v"), 30, (640, 400))
    L = collections.defaultdict(list)

    q_seed = qs[-1]
    step, t = 0, 0.0
    n_steps = int(t_end / C.DT)
    for step in range(n_steps):
        t = step * C.DT
        tp = max(0.0, t - settle)          # pattern time

        # ---- Robot A: hold presentation during settle, then pattern ----
        if t < settle:
            W.position_control(robA, a_j, qs[-1])
        else:
            cube_tgt = T.pattern_pos(tp, phases, C)
            ee_tgt = cube_tgt + [0, 0, EE_ABOVE_CUBE]
            q_full = p.calculateInverseKinematics(
                robA, a_ee, ee_tgt.tolist(), ORN_DOWN,
                maxNumIterations=60, residualThreshold=1e-5)
            q_seed = np.array(q_full[:6])
            W.position_control(robA, a_j, q_seed, gain=0.3)

        # ---- occluder event ----
        if occ_t0 <= t <= occ_t1:
            p.resetBasePositionAndOrientation(env["occluder"],
                                              [0.24, 0.0, 1.02], [0, 0, 0, 1])
        elif t > occ_t1:
            p.resetBasePositionAndOrientation(env["occluder"],
                                              [0.24, 0.0, -1.0], [0, 0, 0, 1])

        # ---- camera @30 Hz, with latency queue ----
        if step % C.CAM_EVERY == 0:
            eye, R_wc = P.camera_pose_from_hand(robB, b_hand)
            rgb, depth = P.render(eye, R_wc)
            last_rgb = rgb.copy()
            found, uv, Z, area = P.detect_red(rgb, depth)
            # median depth hits the cube's visible face -> correct to center
            z_world = P.backproject(uv, Z + C.CUBE_HALF, eye, R_wc) \
                if found else None
            meas_queue.append((step, z_world, found, uv))
            # release measurements older than latency
            while meas_queue and step - meas_queue[0][0] >= \
                    C.CAM_LATENCY_FRAMES * C.CAM_EVERY:
                _, zw, fnd, _ = meas_queue.popleft()
                kf.step(zw if fnd else None)
            L["det_t"].append(t); L["det"].append(int(found))
            if found:
                fx, fy, cx, cy = P.intrinsics()
                L["px_err_t"].append(t)
                L["px_err"].append(float(np.hypot(uv[0] - cx, uv[1] - cy)))

        # ---- Robot B servo @60 Hz ----
        if step % C.CTRL_EVERY == 0 and kf.x is not None:
            est = kf.predict_ahead(C.CAM_LATENCY_FRAMES * cam_dt)
            eye, R_wc = P.camera_pose_from_hand(robB, b_hand)
            e_p, dqB = servo.command(est, eye, R_wc, v_obj=kf.x[3:])
            true_obj = np.array(p.getBasePositionAndOrientation(env["cube"])[0])
            L["t"].append(t)
            L["e_cam"].append(e_p)
            L["dqB"].append(dqB)
            L["obj_true"].append(true_obj)
            L["obj_est"].append(est)
            L["dist"].append(float(np.linalg.norm(true_obj - eye)))
            L["qB"].append(servo.q())

        p.stepSimulation()

        if step % C.CAM_EVERY == 0:
            vw.write(cv2.cvtColor(third_person(last_rgb), cv2.COLOR_RGB2BGR))

    vw.release()
    logs = {k: np.array(v) for k, v in L.items()}
    np.savez(os.path.join(OUT, "logs.npz"), **logs,
             occ=[occ_t0, occ_t1], settle=settle, Tc=Tc, Tl=Tl)
    return res, logs, (occ_t0, occ_t1, settle, Tc, Tl)


def main():
    p.connect(p.DIRECT)

    naive = run_pickup("naive")
    print(f"[naive]   time={naive['time']:.2f}s  energy={naive['energy']:.1f}J")
    opt_res, logs, meta = run_full_demo()
    print(f"[optimal] time={opt_res['time']:.2f}s  "
          f"energy={opt_res['energy']:.1f}J")
    print(f"pattern periods: circle={opt_res['Tc']:.2f}s "
          f"liss={opt_res['Tl']:.2f}s")

    metrics = dict(
        naive_time=naive["time"], naive_energy=naive["energy"],
        opt_time=opt_res["time"], opt_energy=opt_res["energy"],
        Tc=opt_res["Tc"], Tl=opt_res["Tl"],
        occ=[meta[0], meta[1]], settle=meta[2],
    )
    with open(os.path.join(OUT, "metrics.json"), "w") as f:
        json.dump(metrics, f, indent=2)
    np.savez(os.path.join(OUT, "pickup_naive.npz"),
             t=naive["t"], vel=naive["vel"], pwr=naive["pwr"])
    np.savez(os.path.join(OUT, "pickup_opt.npz"),
             t=opt_res["t"], vel=opt_res["vel"], pwr=opt_res["pwr"])
    print("done ->", OUT)


if __name__ == "__main__":
    main()
