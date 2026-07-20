"""Generates all report figures from saved logs."""
import os, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.path.join(HERE, "..", "outputs"))


def main():
    m = json.load(open(os.path.join(OUT, "metrics.json")))
    nv = np.load(os.path.join(OUT, "pickup_naive.npz"))
    op = np.load(os.path.join(OUT, "pickup_opt.npz"))
    L = np.load(os.path.join(OUT, "logs.npz"))

    # ---- Fig 1: naive vs optimal pickup ----
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.6))
    ax[0].plot(nv["t"], np.max(np.abs(nv["vel"]), axis=1), label="naive")
    ax[0].plot(op["t"], np.max(np.abs(op["vel"]), axis=1), label="time-optimal")
    ax[0].axhline(2.5, color="r", ls="--", lw=1, label="joint vel limit")
    ax[0].set(xlabel="time [s]", ylabel="max |q̇| [rad/s]",
              title="Pickup: joint speed profile")
    ax[0].legend(fontsize=8)
    ax[1].plot(nv["t"], np.cumsum(nv["pwr"]) * (nv["t"][1] - nv["t"][0]),
               label="naive")
    ax[1].plot(op["t"], np.cumsum(op["pwr"]) * (op["t"][1] - op["t"][0]),
               label="time-optimal")
    ax[1].set(xlabel="time [s]", ylabel="energy [J]",
              title="Cumulative mechanical energy")
    ax[1].legend(fontsize=8)
    bars = ax[2].bar(["naive\ntime", "opt\ntime"],
                     [m["naive_time"], m["opt_time"]], color=["C0", "C1"])
    ax2b = ax[2].twinx()
    ax2b.bar([2, 3], [m["naive_energy"], m["opt_energy"]],
             color=["C0", "C1"], alpha=0.6)
    ax[2].set_xticks([0, 1, 2, 3],
                     ["naive\ntime", "opt\ntime", "naive\nenergy", "opt\nenergy"])
    ax[2].set_ylabel("time [s]"); ax2b.set_ylabel("energy [J]")
    ax[2].set_title("Task time & energy")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig_pickup_comparison.png"), dpi=140)

    # ---- Fig 2: tracking error ----
    t = L["t"]; e = np.array(L["e_cam"])
    occ = L["occ"]; settle = float(L["settle"])
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for i, lab in enumerate(["x (image right)", "y (image down)", "z (depth)"]):
        ax[0].plot(t, e[:, i], label=lab, lw=1)
    ax[0].plot(t, np.linalg.norm(e, axis=1), "k", lw=1.5, label="‖e‖")
    ax[0].axvspan(occ[0], occ[1], color="gray", alpha=0.3, label="occlusion")
    ax[0].axvline(settle, color="g", ls=":", lw=1)
    ax[0].set(ylabel="camera-frame error [m]", title="Visual tracking error "
              "(object vs desired [0,0,%.2f] in camera frame)" % 0.36)
    ax[0].legend(fontsize=8, ncol=3); ax[0].grid(alpha=0.3)
    det_t, det = L["det_t"], L["det"]
    ax[1].plot(det_t, det, ".", ms=2)
    ax[1].axvspan(occ[0], occ[1], color="gray", alpha=0.3)
    ax[1].set(xlabel="time [s]", ylabel="detected",
              title="Detection availability (0 = occluded/lost)")
    ax[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig_tracking_error.png"), dpi=140)

    # ---- Fig 3: pattern executed vs estimated (y-z plane) ----
    obj = np.array(L["obj_true"]); est = np.array(L["obj_est"])
    msk = t > settle
    fig, ax = plt.subplots(1, 3, figsize=(13, 4))
    ax[0].plot(obj[msk, 1], obj[msk, 2], lw=1, label="true")
    ax[0].plot(est[msk, 1], est[msk, 2], lw=0.8, alpha=0.7, label="KF estimate")
    ax[0].set(xlabel="y [m]", ylabel="z [m]",
              title="Object path in vertical plane"); ax[0].axis("equal")
    ax[0].legend(fontsize=8)
    ax[1].plot(t, obj[:, 0], label="true x (depth)")
    ax[1].plot(t, est[:, 0], alpha=0.7, label="estimated x")
    ax[1].set(xlabel="time [s]", ylabel="x [m]",
              title="Perpendicular sinusoidal motion"); ax[1].legend(fontsize=8)
    ax[1].grid(alpha=0.3)
    ax[2].plot(t, L["dist"], label="camera–object distance")
    ax[2].axhline(0.36, color="r", ls="--", lw=1, label="desired 0.36 m")
    ax[2].axvspan(occ[0], occ[1], color="gray", alpha=0.3)
    ax[2].set(xlabel="time [s]", ylabel="[m]", title="Stand-off regulation")
    ax[2].legend(fontsize=8); ax[2].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig_pattern_tracking.png"), dpi=140)

    # ---- Fig 4: Robot B joints ----
    dq = np.array(L["dqB"]); qB = np.array(L["qB"])
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for i in range(7):
        ax[0].plot(t, dq[:, i], lw=0.8, label=f"j{i+1}")
    ax[0].axhline(2.0, color="r", ls="--", lw=1)
    ax[0].axhline(-2.0, color="r", ls="--", lw=1)
    ax[0].set(xlabel="time [s]", ylabel="q̇ [rad/s]",
              title="Robot B commanded joint velocities (limit ±2)")
    ax[0].legend(fontsize=7, ncol=4)
    lo = [-2.897, -1.763, -2.897, -3.072, -2.897, -0.018, -2.897]
    hi = [2.897, 1.763, 2.897, -0.07, 2.897, 3.752, 2.897]
    for i in range(7):
        ax[1].plot(t, (qB[:, i] - lo[i]) / (hi[i] - lo[i]), lw=0.8,
                   label=f"j{i+1}")
    ax[1].axhline(0, color="r", lw=1); ax[1].axhline(1, color="r", lw=1)
    ax[1].set(xlabel="time [s]", ylabel="normalized position",
              title="Robot B joints within limits (0..1)")
    ax[1].legend(fontsize=7, ncol=4)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fig_robotB_joints.png"), dpi=140)
    print("figures written")


if __name__ == "__main__":
    main()
