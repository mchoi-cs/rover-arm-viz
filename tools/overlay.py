"""Overlay the registered URDF chain on the CAD export."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

posed = np.load("/tmp/armviz/overlay_posed.npz")
obj = np.load("/tmp/armviz/overlay_obj.npy")

COLORS = {"L1": "#e53e3e", "L2": "#dd6b20", "L3": "#d69e2e",
          "L4": "#38a169", "L5": "#3182ce", "L6": "#805ad5", "L7": "#d53f8c"}
VIEWS = [(0, 2, "X (m)", "Z (m)", "side"), (1, 2, "Y (m)", "Z (m)", "front"), (0, 1, "X (m)", "Y (m)", "top")]

fig, axes = plt.subplots(2, 3, figsize=(17, 11), facecolor="white")

for col, (a, b, la, lb, title) in enumerate(VIEWS):
    ax = axes[0, col]
    ax.scatter(obj[:, a], obj[:, b], s=0.5, c="#9aa5b1", alpha=0.30, linewidths=0)
    ax.set_title(f"CAD export alone — {title}", fontsize=11)

    ax = axes[1, col]
    ax.scatter(obj[:, a], obj[:, b], s=0.6, c="#cbd2d9", alpha=0.55, linewidths=0)
    for name in sorted(posed.files):
        p = posed[name]
        ax.scatter(p[:, a], p[:, b], s=0.5, c=COLORS[name], alpha=0.55,
                   linewidths=0, label=name if col == 0 else None)
    ax.set_title(f"URDF links registered onto CAD — {title}", fontsize=11)

for col, (a, b, la, lb, _t) in enumerate(VIEWS):
    for row in (0, 1):
        ax = axes[row, col]
        ax.set_xlabel(la); ax.set_ylabel(lb)
        ax.set_aspect("equal"); ax.grid(alpha=0.25, linewidth=0.5)
        ax.set_xlim(-0.95, 0.45); ax.set_ylim(-0.30, 0.90)

leg = axes[1, 0].legend(loc="upper left", markerscale=14, fontsize=9, framealpha=0.95)
leg.set_title("URDF link")

fig.suptitle("arm_urdf registered onto the UOR25 CAD export — median 2.7 mm, RMS 8.8 mm",
             fontsize=15, weight="bold")
fig.tight_layout()
fig.savefig("/tmp/armviz/overlay.png", dpi=110)
print("wrote /tmp/armviz/overlay.png")
