"""Replay a keystroke sequence through the real protocol path and plot the result.

Mimics exactly what mservo_gui_web does in --demo mode: build a frame with
mservo_protocol, loop it back, parse it, update the mirrored velocities, then
step ArmSim from the timer. No NiceGUI, no ROS, no arm.
"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, "/Users/mike/Desktop/code/rover-folders/rover_workspace/src/robotic_arm_controls")

from robotic_arm_controls import arm_sim, mservo_protocol as proto  # noqa: E402

SPEED = 0.7
DT = 0.1  # the GUI's ui.timer(0.1, tick) period

# (seconds, description, frame) — the keystrokes a user would press.
SCRIPT = [
    (2.0, "H  shoulder +", proto.set_velocities([0, 0, 0, 0, SPEED, 0])),
    (2.5, "h  elbow +", proto.set_velocities([0, 0, 0, 0, 0, SPEED])),
    (1.0, "0  zero velocities", proto.set_velocities([0] * 6)),
    (3.0, "A  tower +", proto.set_velocities([SPEED, 0, 0, 0, 0, 0])),
    (2.0, "S  wrist pitch + and tower +", proto.set_velocities([SPEED, SPEED, 0, 0, 0, 0])),
    (2.0, "D  wrist roll + (continuous)", proto.set_velocities([0, 0, 1.0, 0, 0, 0])),
    (1.5, "SPACE  e-stop", proto.estop()),
    (2.0, "g  shoulder -", proto.set_velocities([0, 0, 0, 0, -SPEED, 0])),
]

sim = arm_sim.ArmSim()
jv = {j: 0.0 for j in proto.JOINT_IDS}
t = 0.0
times, tracks, events = [], {j: [] for j in arm_sim.URDF_JOINTS}, []

for duration, label, frame in SCRIPT:
    # --- what MservoState._ingest does with a frame off the bus ---
    info = proto.parse(frame)
    if info["type"] == "S":
        for i, j in enumerate(proto.JOINT_IDS):
            jv[j] = info["velocities"][i] if i < len(info["velocities"]) else 0.0
    elif info["type"] in ("stop", "set0"):
        for j in jv:
            jv[j] = 0.0
        if info["type"] == "set0":
            sim.zero_positions()

    events.append((t, label))
    for _ in range(int(duration / DT)):
        sim.step(jv, DT)
        t += DT
        times.append(t)
        for j, a in sim.angles_deg().items():
            tracks[j].append(a)

print(f"simulated {t:.1f} s at {1/DT:.0f} Hz")
for line in sim.describe():
    print("  " + line)
print(f"\nfinal csv to renderer: {sim.angles_csv()}")

fig, ax = plt.subplots(figsize=(14, 6), facecolor="white")
for j in arm_sim.URDF_JOINTS:
    wire = next(w for w, u in sim.mapping.items() if u == j)
    ax.plot(times, tracks[j], linewidth=2, label=f"{j} ({wire})")
for et, label in events:
    ax.axvline(et, color="#a0aec0", linestyle=":", linewidth=1)
    ax.text(et + 0.05, ax.get_ylim()[1], label, rotation=90, va="top",
            fontsize=8, color="#4a5568")
ax.set_xlabel("time (s)")
ax.set_ylabel("joint angle (deg)")
ax.set_title("arm_sim: keystrokes -> /arm_cmd frames -> integrated joint angles",
             fontsize=13, weight="bold")
ax.grid(alpha=0.3)
ax.legend(loc="lower left", ncol=6, fontsize=9)
fig.tight_layout()
fig.savefig("/tmp/armviz/trace.png", dpi=110)
print("wrote /tmp/armviz/trace.png")
