"""Generates the flowchart appendix: process blocks and information flow."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "outputs"))

FA = dict(arrowstyle="-|>", mutation_scale=14, lw=1.4, color="0.25")


def box(ax, x, y, w, h, text, fc="#dbe9f6", ec="#3b6ea5", fs=8.5):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.012",
                                fc=fc, ec=ec, lw=1.3))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center",
            fontsize=fs, wrap=True)


def arrow(ax, p0, p1, label=None, color="0.25", ls="-", dy=0.012):
    ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle="-|>", mutation_scale=13,
                                 lw=1.3, color=color, linestyle=ls))
    if label:
        mx, my = (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2 + dy
        ax.text(mx, my, label, fontsize=7.2, ha="center", color=color)


def main():
    fig, ax = plt.subplots(figsize=(12.5, 8.2))
    ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")
    ax.set_title("System flowchart — process blocks and information flow",
                 fontsize=12)

    # ---------- Robot A column (left) ----------
    ax.text(0.16, 0.965, "ROBOT A (UR5 + suction) — feed-forward, no vision",
            fontsize=9.5, ha="center", weight="bold", color="#3b6ea5")
    box(ax, 0.03, 0.855, 0.26, 0.07,
        "Task waypoints\nhome → pre-grasp → grasp → lift → present")
    box(ax, 0.03, 0.745, 0.26, 0.07,
        "IK (seeded, damped)\njoint-space path $q_0 \\ldots q_4$")
    box(ax, 0.03, 0.615, 0.26, 0.09,
        "Time-optimal scaling\nsynchronized trapezoid (bang–coast–bang)\n"
        "$|\\dot q|\\leq v_{max},\\ |\\ddot q|\\leq a_{max}$", fc="#fde9d9",
        ec="#c55a11")
    box(ax, 0.03, 0.49, 0.26, 0.08,
        "Pattern generator\ncircle ↔ figure-eight in plane\n+ depth sinusoid; "
        "period from\nbisection time-scaling", fc="#fde9d9", ec="#c55a11")
    box(ax, 0.03, 0.375, 0.26, 0.07,
        "Online IK (warm-started)\n+ joint position control @240 Hz")
    box(ax, 0.03, 0.255, 0.26, 0.07,
        "UR5 joints / suction constraint\n(PyBullet dynamics)")

    arrow(ax, (0.16, 0.855), (0.16, 0.815))
    arrow(ax, (0.16, 0.745), (0.16, 0.705))
    arrow(ax, (0.16, 0.615), (0.16, 0.57), "after pickup")
    arrow(ax, (0.16, 0.49), (0.16, 0.445))
    arrow(ax, (0.16, 0.375), (0.16, 0.325))

    # ---------- physical world (center bottom) ----------
    box(ax, 0.36, 0.14, 0.28, 0.09,
        "PHYSICAL WORLD\nobject pose (cube on suction stick)\n"
        "occluder events, latency", fc="#e2efda", ec="#538135", fs=9)
    arrow(ax, (0.29, 0.285), (0.40, 0.225), "object motion")

    # ---------- Robot B column (right) ----------
    ax.text(0.82, 0.965, "ROBOT B (Franka 7-DoF) — vision only, no shared state",
            fontsize=9.5, ha="center", weight="bold", color="#843c0c")
    box(ax, 0.68, 0.855, 0.28, 0.07,
        "Wrist RGB-D camera @30 Hz\n(2-frame latency)", fc="#fff2cc",
        ec="#bf8f00")
    box(ax, 0.68, 0.745, 0.28, 0.07,
        "Detection: HSV segmentation\ncentroid + median depth", fc="#fff2cc",
        ec="#bf8f00")
    box(ax, 0.68, 0.625, 0.28, 0.08,
        "Back-projection to 3-D\n(intrinsics + hand–eye extrinsics\n"
        "from Robot B's own FK)", fc="#fff2cc", ec="#bf8f00")
    box(ax, 0.68, 0.50, 0.28, 0.08,
        "Kalman filter (const-velocity)\nlatency compensation, occlusion\n"
        "coasting with bounded hold", fc="#fde9d9", ec="#c55a11")
    box(ax, 0.68, 0.365, 0.28, 0.09,
        "PBVS control law (camera frame)\n$\\xi = [K_p e_p;\\ K_o e_o]$ + "
        "velocity feed-forward\nDLS $J^+$ + null-space centering\n"
        "+ joint-limit guard", fc="#fde9d9", ec="#c55a11")
    box(ax, 0.68, 0.255, 0.28, 0.07,
        "Franka joint velocity control\n@60 Hz (7 DoF, redundant)")

    arrow(ax, (0.82, 0.855), (0.82, 0.815))
    arrow(ax, (0.82, 0.745), (0.82, 0.705))
    arrow(ax, (0.82, 0.625), (0.82, 0.58))
    arrow(ax, (0.82, 0.50), (0.82, 0.455), "$\\hat p,\\ \\hat v$ (world)")
    arrow(ax, (0.82, 0.365), (0.82, 0.325))
    arrow(ax, (0.64, 0.20), (0.75, 0.255), "joint torques")
    arrow(ax, (0.60, 0.23), (0.70, 0.855), "photons only\n(no state sharing)",
          color="#bf8f00", ls="--")

    # decentralization divider
    ax.plot([0.5, 0.5], [0.30, 0.95], color="0.6", ls=":", lw=1.5)
    ax.text(0.5, 0.29, "decentralized: only the object's appearance\n"
            "crosses this boundary", fontsize=8, ha="center", style="italic",
            color="0.35")

    fig.savefig(os.path.join(OUT, "fig_flowchart.png"), dpi=150,
                bbox_inches="tight")
    print("flowchart written")


if __name__ == "__main__":
    main()
