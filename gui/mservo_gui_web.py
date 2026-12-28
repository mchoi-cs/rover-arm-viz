#!/usr/bin/python3
"""
MSERVO GUI — web edition (operator telemetry console).

A NiceGUI browser console for the manual joint-space arm. Normally it is a real
ROS 2 node: it publishes std_msgs/String on /arm_cmd (m_router forwards to the arm
Mega over serial) and subscribes to the SAME topic so the display mirrors every
frame on the bus — its own commands plus ik_joy_controls / ik_keyboard_controls.

It also has a standalone DEMO mode (--demo, or automatic when ROS isn't
importable) that runs the identical UI with a local loopback "bus" and NO ROS —
so you can preview/demo the exact interface on any laptop with just NiceGUI, no
arm and no ROS required.

This is the web counterpart to mservo_gui_term.py and shares the exact same wire
grammar via mservo_protocol, so the terminal GUI, this web GUI, and the firmware
never drift apart. v1 is MIRROR-ONLY: it reflects commanded state and integrates
open-loop joint angles via arm_sim; it does NOT read back real hardware feedback
(m_router only logs the arm's f;/g; frames today).

Run it (real ROS):
    ros2 run robotic_arm_controls mservo_gui_web
    # then open http://<this-machine>:8080
Run it (standalone preview, no ROS/arm):
    pip install nicegui
    cd .../robotic_arm_controls/robotic_arm_controls
    python3 mservo_gui_web.py --demo        # auto-opens a browser
Optional env:
    ARM_CMD_TOPIC   topic to publish/mirror (default: arm_cmd)
    MSERVO_WEB_HOST bind host (default: 0.0.0.0)
    MSERVO_WEB_PORT bind port (default: 8080)

Keyboard (mirrors the terminal GUI):
  a/A TW  s/S WP  d/D WR  f/F EE  g/G SL  h/H EL   (lower=-speed, UPPER=+speed)
  0 zero vel   SPACE E-STOP   1-4 toggle stepper   k set0   v verbose
  ArrowUp/Down speed +/-       u/j/n camera up/stop/down
"""

from collections import deque
import csv
import io
import os
import sys
import threading
import time

from nicegui import app, ui

# ROS is optional so the UI can be previewed standalone (--demo).
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    _HAVE_ROS = True
except Exception:
    _HAVE_ROS = False

# Protocol + simulator imports work both as an installed ROS package and when
# the file is run directly from its own directory for a standalone preview.
try:
    from robotic_arm_controls import arm_sim
    from robotic_arm_controls import mservo_protocol as proto
except ImportError:
    import arm_sim
    import mservo_protocol as proto

# joint id -> the lowercase jog key (uppercase of the same key = +direction)
JOINT_KEYS = {"a": "TW", "s": "WP", "d": "WR", "f": "EE", "g": "SL", "h": "EL"}
JOINT_HOTKEY_BY_ID = {v: k for k, v in JOINT_KEYS.items()}

# Human-readable names shown in the UI. Wire ids stay TW/WP/WR/EE/SL/EL to match
# the firmware Joint_ID enum; only these display labels change if the physical
# mapping is ever corrected (see the parked remap task).
JOINT_LABELS = {
    "TW": "Tower Yaw",
    "WP": "Wrist Pitch",
    "WR": "Wrist Roll",
    "EE": "End Effector",
    "SL": "Shoulder Act.",
    "EL": "Elbow Act.",
}

JOINT_TRACE_COLORS = {
    "TW": "#38bdf8",
    "WP": "#f472b6",
    "WR": "#a78bfa",
    "EE": "#fbbf24",
    "SL": "#34d399",
    "EL": "#fb923c",
}

SPEED_MIN, SPEED_MAX, SPEED_STEP = 0.4, 1.0, 0.1
TELEM_WINDOW = 100   # 10.0 s at 10 Hz
HISTORY_LIMIT = 3600  # 6 min of 10 Hz samples for CSV export

CONSOLE_CSS = """
@import url('https://fonts.googleapis.com/css2?family=IBM+Plex+Mono:wght@400;500;600&family=IBM+Plex+Sans:wght@400;500;600;700&display=swap');

body {
    background-color: #090d12 !important;
    color: #e2e8f0 !important;
    font-family: 'IBM Plex Sans', -apple-system, BlinkMacSystemFont, sans-serif !important;
}
.mono {
    font-family: 'IBM Plex Mono', ui-monospace, SFMono-Regular, Menlo, monospace !important;
    font-variant-numeric: tabular-nums;
}
.panel {
    background-color: #0f1620;
    border: 1px solid #1e293b;
    border-radius: 4px;
}
.panel-header {
    background-color: #131c28;
    border-bottom: 1px solid #1e293b;
    padding: 6px 12px;
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 0.08em;
    text-transform: uppercase;
    color: #94a3b8;
}
.kbd-tag {
    background-color: #090d12;
    border: 1px solid #334155;
    border-radius: 3px;
    padding: 1px 5px;
    font-size: 11px;
    color: #cbd5e1;
}
.bipolar-track {
    position: relative;
    height: 14px;
    background-color: #090d12;
    border: 1px solid #1e293b;
    border-radius: 2px;
    overflow: hidden;
}
.bipolar-center {
    position: absolute;
    left: 50%;
    top: 0;
    bottom: 0;
    width: 1px;
    background-color: #475569;
    z-index: 2;
}
.bipolar-fill-neg {
    position: absolute;
    top: 1px;
    bottom: 1px;
    right: 50%;
    width: 0%;
    background: linear-gradient(90deg, #f59e0b, #ef4444);
    transition: width 60ms linear;
}
.bipolar-fill-pos {
    position: absolute;
    top: 1px;
    bottom: 1px;
    left: 50%;
    width: 0%;
    background: linear-gradient(90deg, #0ea5e9, #10b981);
    transition: width 60ms linear;
}
.ctrl-btn {
    background-color: #16202e !important;
    border: 1px solid #293548 !important;
    color: #e2e8f0 !important;
    border-radius: 3px !important;
    min-height: 26px !important;
    padding: 0 8px !important;
    font-size: 12px !important;
}
.ctrl-btn:hover {
    border-color: #38bdf8 !important;
    background-color: #1e2b3c !important;
}
.estop-btn {
    background: linear-gradient(180deg, #b91c1c 0%, #7f1d1d 100%) !important;
    border: 1px solid #ef4444 !important;
    color: #fecaca !important;
    border-radius: 3px !important;
}
.estop-btn:hover {
    background: linear-gradient(180deg, #dc2626 0%, #991b1b 100%) !important;
    color: #ffffff !important;
}
"""


class MservoState:
    """ROS-agnostic state, command builders, and open-loop kinematic telemetry."""

    demo = False

    def __init__(self, topic: str):
        self.topic = topic
        # Mirrored state — driven by frames coming back on the bus (_ingest), not
        # directly by UI actions (which only emit).
        self.jv = {j: 0.0 for j in proto.JOINT_IDS}
        self.steppers = {1: False, 2: False, 3: False, 4: False}
        self.speed = 0.7
        self.verbose = False
        self.estopped = False
        self.camera = "stop"
        self.rx_count = 0
        self.rx_timestamps = deque(maxlen=60)
        self.log = []            # newest last
        self.last_action = ""
        self.t0 = time.monotonic()
        self._last_sim_t = self.t0

        # Open-loop joint integrator (commanded velocity -> estimated URDF angle).
        self.sim = arm_sim.ArmSim()
        self.chart_paused = False
        self.chart_mode = "vel"  # "vel" (multiplier) or "pos" (integrated deg)
        self.telem_times = deque(maxlen=TELEM_WINDOW)
        self.telem_vel = {j: deque(maxlen=TELEM_WINDOW) for j in proto.JOINT_IDS}
        self.telem_deg = {j: deque(maxlen=TELEM_WINDOW) for j in proto.JOINT_IDS}
        self.session_rows = deque(maxlen=HISTORY_LIMIT)

    # ── Transmit (subclass-specific) ─────────────────────────────────────────

    def _emit(self, frame: str):
        raise NotImplementedError

    def send(self, frame: str, label: str = ""):
        if label:
            self.last_action = label
        self._emit(frame)

    # ── Command builders (publish only) ──────────────────────────────────────

    def jog(self, joint: str, sign: int):
        vals = [self.jv[j] for j in proto.JOINT_IDS]
        vals[proto.JOINT_IDS.index(joint)] = round(sign * self.speed, 2)
        self.send(proto.set_velocities(vals),
                  f"{joint} ({JOINT_LABELS[joint]}) -> {'+' if sign > 0 else '-'}{self.speed:.2f}")

    def zero_velocities(self):
        self.send(proto.set_velocities([0.0] * len(proto.JOINT_IDS)), "zero velocities")

    def set_speed(self, value: float):
        self.speed = round(max(SPEED_MIN, min(SPEED_MAX, value)), 2)
        vals = [self.jv[j] for j in proto.JOINT_IDS]
        if any(v != 0.0 for v in vals):
            vals = [round((1 if v > 0 else -1) * self.speed, 2) if v != 0.0 else 0.0
                    for v in vals]
            self.send(proto.set_velocities(vals), f"speed -> {self.speed:.2f}")

    def bump_speed(self, delta: float):
        self.set_speed(self.speed + delta)

    def estop(self):
        self.send(proto.estop(), "E-STOP")

    def set0(self):
        self.send(proto.zero_all(), "set0 (zero encoders)")

    def toggle_verbose(self):
        self.send(proto.toggle_verbose(), "verbose toggle")

    def toggle_stepper(self, n: int):
        self.send(proto.toggle_stepper(n), f"stepper{n} ({proto.STEPPERS[n]})")

    def camera_servo(self, direction: str):
        self.send(proto.camera_servo(direction), f"camera servo {direction}")

    def send_raw(self, text: str):
        text = (text or "").strip()
        if text:
            self.send(proto.raw(text), f"serial: {text}")

    # ── Bus mirroring + telemetry sampling ───────────────────────────────────

    def _ingest(self, frame: str):
        """Reflect one frame seen on the bus (our echo + external publishers)."""
        now = time.monotonic()
        self.rx_count += 1
        self.rx_timestamps.append(now)
        self.log.append(f"{time.strftime('%H:%M:%S')}  {frame}")
        self.log = self.log[-200:]

        info = proto.parse(frame)
        t = info["type"]
        if t == "S":
            vels = info["velocities"]
            for i, j in enumerate(proto.JOINT_IDS):
                self.jv[j] = round(vels[i], 2) if i < len(vels) else 0.0
            if any(v != 0.0 for v in self.jv.values()):
                self.estopped = False
        elif t == "set0":
            for j in self.jv:
                self.jv[j] = 0.0
            self.sim.zero_positions()
        elif t == "stop":
            self.estopped = True
            for j in self.jv:
                self.jv[j] = 0.0
        elif t == "v":
            self.verbose = not self.verbose
        elif t == "stepper":
            n = info["n"]
            if n in self.steppers:
                self.steppers[n] = not self.steppers[n]
        elif t in ("svu", "svd", "svs"):
            self.camera = {"svu": "up", "svd": "down", "svs": "stop"}[t]

    def rx_rate_hz(self) -> float:
        """Compute recent bus frame rate over a 2-second sliding window."""
        now = time.monotonic()
        recent = [t for t in self.rx_timestamps if now - t <= 2.0]
        return len(recent) / 2.0

    def step_telemetry(self):
        """Advance arm_sim and append one sample to the rolling telemetry buffers."""
        now = time.monotonic()
        dt = max(0.0, min(0.5, now - self._last_sim_t))
        self._last_sim_t = now
        self.sim.step(self.jv, dt)

        rel_t = round(now - self.t0, 2)
        deg_by_urdf = self.sim.angles_deg()

        row = {"t_sec": f"{rel_t:.2f}", "rx_count": self.rx_count, "estop": int(self.estopped)}
        for j in proto.JOINT_IDS:
            u = self.sim.mapping[j]
            row[f"{j}_vel"] = f"{self.jv[j]:.3f}"
            row[f"{j}_{u}_deg"] = f"{deg_by_urdf[u]:.2f}"
        self.session_rows.append(row)

        if not self.chart_paused:
            self.telem_times.append(f"{rel_t:.1f}s")
            for j in proto.JOINT_IDS:
                u = self.sim.mapping[j]
                self.telem_vel[j].append(round(self.jv[j], 3))
                self.telem_deg[j].append(round(deg_by_urdf[u], 2))

    def clear_telemetry(self):
        """Clear rolling chart and recorded CSV rows."""
        self.telem_times.clear()
        for j in proto.JOINT_IDS:
            self.telem_vel[j].clear()
            self.telem_deg[j].clear()
        self.session_rows.clear()
        self.last_action = "telemetry buffer cleared"

    def export_csv_bytes(self) -> bytes:
        """Serialize recorded telemetry samples to CSV bytes for browser download."""
        buf = io.StringIO()
        fields = ["t_sec", "rx_count", "estop"]
        for j in proto.JOINT_IDS:
            u = self.sim.mapping[j]
            fields.extend([f"{j}_vel", f"{j}_{u}_deg"])
        writer = csv.DictWriter(buf, fieldnames=fields)
        writer.writeheader()
        for r in self.session_rows:
            writer.writerow(r)
        return buf.getvalue().encode("utf-8")


class DemoNode(MservoState):
    """Standalone preview: no ROS. Emitting a frame just loops it straight back
    through _ingest, exactly as the real bus subscription would echo it."""

    demo = True

    def _emit(self, frame: str):
        self._ingest(frame)


if _HAVE_ROS:

    class MservoWebNode(Node, MservoState):
        """Real ROS 2 node: publish to /arm_cmd, mirror the bus."""

        demo = False

        def __init__(self, node_name: str = "mservo_gui_web"):
            topic = os.environ.get("ARM_CMD_TOPIC", "arm_cmd")
            Node.__init__(self, node_name)
            MservoState.__init__(self, topic)
            self.get_logger().info(f"Started node at: {self.get_fully_qualified_name()}")
            self.pub = self.create_publisher(String, f"/{topic}", 20)
            self.sub = self.create_subscription(String, f"/{topic}", self._on_msg, 20)

        def _emit(self, frame: str):
            msg = String()
            msg.data = frame
            self.pub.publish(msg)

        def _on_msg(self, msg: String):
            self._ingest(msg.data)


# Shared node instance (one per process; every browser client drives the same arm).
_node: MservoState = None


def _handle_key(e):
    """Mirror the terminal GUI hotkeys. Only acts on key-down (ignore repeats)."""
    if _node is None or not e.action.keydown or e.action.repeat:
        return
    name = getattr(e.key, "name", str(e.key))

    if name in ("ArrowUp", "Up"):
        _node.bump_speed(+SPEED_STEP)
        return
    if name in ("ArrowDown", "Down"):
        _node.bump_speed(-SPEED_STEP)
        return
    if name == " " or name.lower() == "space":
        _node.estop()
        return

    ch = name if len(name) == 1 else ""
    low = ch.lower()
    if low in JOINT_KEYS:
        _node.jog(JOINT_KEYS[low], +1 if e.modifiers.shift else -1)
    elif ch in ("1", "2", "3", "4"):
        _node.toggle_stepper(int(ch))
    elif low == "0":
        _node.zero_velocities()
    elif low == "k":
        _node.set0()
    elif low == "v":
        _node.toggle_verbose()
    elif low == "u":
        _node.camera_servo("up")
    elif low == "j":
        _node.camera_servo("stop")
    elif low == "n":
        _node.camera_servo("down")


def _build_echart_options(mode: str) -> dict:
    """Create initial ECharts configuration for the dark telemetry strip chart."""
    y_label = "Vel. mult (-1..+1)" if mode == "vel" else "Est. Angle (deg)"
    return {
        "animation": False,
        "backgroundColor": "transparent",
        "grid": {"left": 56, "right": 16, "top": 28, "bottom": 24},
        "legend": {
            "top": 2,
            "right": 8,
            "textStyle": {"color": "#94a3b8", "fontSize": 11, "fontFamily": "IBM Plex Mono"},
            "itemWidth": 12,
            "itemHeight": 8,
        },
        "tooltip": {
            "trigger": "axis",
            "backgroundColor": "#0f1620",
            "borderColor": "#334155",
            "textStyle": {"color": "#e2e8f0", "fontSize": 11, "fontFamily": "IBM Plex Mono"},
        },
        "xAxis": {
            "type": "category",
            "data": [],
            "boundaryGap": False,
            "axisLine": {"lineStyle": {"color": "#334155"}},
            "axisLabel": {"color": "#64748b", "fontSize": 10, "fontFamily": "IBM Plex Mono"},
        },
        "yAxis": {
            "type": "value",
            "name": y_label,
            "nameTextStyle": {"color": "#64748b", "fontSize": 10, "fontFamily": "IBM Plex Mono"},
            "min": -1.05 if mode == "vel" else None,
            "max": 1.05 if mode == "vel" else None,
            "splitLine": {"lineStyle": {"color": "#1e293b", "type": "dashed"}},
            "axisLabel": {"color": "#64748b", "fontSize": 10, "fontFamily": "IBM Plex Mono"},
        },
        "series": [
            {
                "name": j,
                "type": "line",
                "showSymbol": False,
                "data": [],
                "lineStyle": {"width": 1.8, "color": JOINT_TRACE_COLORS[j]},
                "itemStyle": {"color": JOINT_TRACE_COLORS[j]},
            }
            for j in proto.JOINT_IDS
        ],
    }


@ui.page("/")
def index():
    node = _node
    ui.add_head_html(f"<style>{CONSOLE_CSS}</style>")
    ui.dark_mode().enable()
    ui.keyboard(on_key=_handle_key, ignore=["input", "select", "textarea"])
    ui.colors(primary="#0284c7", dark="#0f1620")

    with ui.column().classes("w-full max-w-[1440px] mx-auto gap-3 p-3"):
        # ── Top Telemetry Status Bar ─────────────────────────────────────────
        with ui.row().classes(
            "panel w-full items-center justify-between px-4 py-2 gap-4 flex-wrap"
        ):
            with ui.row().classes("items-center gap-3"):
                estop_led = ui.element("div").classes(
                    "w-3 h-3 rounded-full bg-emerald-400 shadow-[0_0_8px_#34d399]"
                )
                ui.label("UOR // MSERVO ARM TELEMETRY CONSOLE").classes(
                    "text-sm font-semibold tracking-wider text-slate-100"
                )
                mode_text = "LOOPBACK SIM (NO ROS)" if node.demo else "ROS 2 LIVE"
                mode_cls = (
                    "border-amber-500/50 text-amber-300 bg-amber-950/40"
                    if node.demo
                    else "border-sky-500/50 text-sky-300 bg-sky-950/40"
                )
                ui.label(mode_text).classes(
                    f"mono text-[11px] px-2 py-0.5 border rounded {mode_cls}"
                )
                estop_banner = ui.label("STATE: ARMED").classes(
                    "mono text-xs font-semibold px-2.5 py-0.5 rounded "
                    "bg-emerald-950/70 text-emerald-300 border border-emerald-600/50"
                )

            with ui.row().classes("items-center gap-5 mono text-xs text-slate-400"):
                bus_lbl = ui.label(f"TOPIC /{node.topic}")
                rx_lbl = ui.label("RX: 0")
                hz_lbl = ui.label("RATE: 0.0 Hz")
                cam_lbl = ui.label("CAM: STOP")
                vb_lbl = ui.label("VERBOSE: OFF")
                ui.button(
                    "EXPORT CSV",
                    on_click=lambda: ui.download(
                        node.export_csv_bytes(),
                        f"arm_telemetry_{int(time.time())}.csv",
                    ),
                ).props("flat dense").classes("ctrl-btn mono")

        # ── Main 2-Column Operator Grid ──────────────────────────────────────
        with ui.element("div").classes(
            "w-full grid grid-cols-1 lg:grid-cols-12 gap-3 items-start"
        ):
            # ══════════════════════════════════════════════════════════════════
            # LEFT COLUMN (7 cols): Joint Command Matrix + Hardware Controls
            # ══════════════════════════════════════════════════════════════════
            with ui.column().classes("lg:col-span-7 w-full gap-3"):
                # ── Joint Space Velocity & Integrated Pose Matrix ────────────
                with ui.column().classes("panel w-full gap-0"):
                    with ui.row().classes("panel-header w-full items-center justify-between"):
                        ui.label("JOINT-SPACE VELOCITY & OPEN-LOOP POSE MATRIX")
                        with ui.row().classes("items-center gap-2"):
                            ui.label("KEYS: lowercase = −  |  SHIFT = +").classes(
                                "mono text-[10px] text-slate-400 normal-case"
                            )

                    # Table column headers
                    with ui.row().classes(
                        "w-full items-center px-3 py-1.5 border-b border-slate-800/80 "
                        "text-[10px] uppercase tracking-wider text-slate-500 mono gap-2"
                    ):
                        ui.label("JOINT").classes("w-36")
                        ui.label("KEY").classes("w-14 text-center")
                        ui.label("JOG").classes("w-16 text-center")
                        ui.label("SIGNED VELOCITY (-1.0 .. 0 .. +1.0)").classes("grow text-center")
                        ui.label("CMD VEL").classes("w-16 text-right")
                        ui.label("EST POSE (URDF)").classes("w-28 text-right")

                    joint_rows = {}
                    for j in proto.JOINT_IDS:
                        hk = JOINT_HOTKEY_BY_ID[j]
                        with ui.row().classes(
                            "w-full items-center px-3 py-2 border-b border-slate-800/50 "
                            "hover:bg-slate-900/50 gap-2 flex-nowrap"
                        ):
                            # Joint identifier + label
                            with ui.row().classes("w-36 items-baseline gap-1.5 flex-nowrap"):
                                ui.label(j).classes("mono text-xs font-semibold text-sky-400 w-7")
                                ui.label(JOINT_LABELS[j]).classes(
                                    "text-xs text-slate-300 truncate"
                                )

                            # Keybind badge
                            with ui.row().classes("w-14 justify-center"):
                                ui.label(f"{hk}/{hk.upper()}").classes("kbd-tag mono")

                            # Jog -/+ buttons
                            with ui.row().classes("w-16 justify-center gap-1 flex-nowrap"):
                                ui.button(
                                    "−", on_click=lambda _=None, jj=j: node.jog(jj, -1)
                                ).props("flat dense").classes("ctrl-btn mono w-7")
                                ui.button(
                                    "+", on_click=lambda _=None, jj=j: node.jog(jj, +1)
                                ).props("flat dense").classes("ctrl-btn mono w-7")

                            # Center-zero bi-directional velocity bar
                            with ui.element("div").classes("bipolar-track grow"):
                                ui.element("div").classes("bipolar-center")
                                neg_fill = ui.element("div").classes("bipolar-fill-neg")
                                pos_fill = ui.element("div").classes("bipolar-fill-pos")

                            # Signed numeric velocity
                            vel_lbl = ui.label("+0.00").classes(
                                "mono text-xs w-16 text-right text-slate-400"
                            )

                            # Integrated angle (deg) from arm_sim
                            pose_lbl = ui.label("q?:   +0.0°").classes(
                                "mono text-xs w-28 text-right text-slate-300"
                            )

                            joint_rows[j] = (neg_fill, pos_fill, vel_lbl, pose_lbl)

                    # Master Speed Scalar + Zero Actions Footer
                    with ui.row().classes(
                        "w-full items-center justify-between px-3 py-2.5 bg-slate-950/40 gap-4"
                    ):
                        with ui.row().classes("items-center gap-3 grow"):
                            ui.label("SPEED SCALAR").classes(
                                "mono text-[11px] text-slate-400 w-28"
                            )
                            ui.label("↑/↓").classes("kbd-tag mono")
                            speed_slider = ui.slider(
                                min=SPEED_MIN, max=SPEED_MAX, step=SPEED_STEP, value=node.speed,
                            ).classes("grow").on(
                                "update:model-value", lambda e: node.set_speed(float(e.args))
                            )
                            speed_lbl = ui.label(f"{int(node.speed * 100)}%").classes(
                                "mono text-xs font-semibold text-sky-300 w-12 text-right"
                            )

                        with ui.row().classes("items-center gap-2"):
                            ui.button(
                                "ZERO VEL [0]", on_click=node.zero_velocities
                            ).props("flat dense").classes("ctrl-btn mono")
                            ui.button(
                                "ZERO ENC [k]", on_click=node.set0
                            ).props("flat dense").classes("ctrl-btn mono")

                # ── Stepper Drivers, Camera & Safety Interlocks ──────────────
                with ui.column().classes("panel w-full gap-0"):
                    with ui.row().classes("panel-header w-full items-center justify-between"):
                        ui.label("DRIVER CHANNELS, CAMERA SERVO & SAFETY INTERLOCK")
                        collision_lbl = ui.label("LIMITS / COLLISION: OK").classes(
                            "mono text-[11px] text-emerald-400 normal-case"
                        )

                    with ui.row().classes(
                        "w-full items-center justify-between p-3 gap-3 flex-wrap"
                    ):
                        # 4 stepper driver enable toggles
                        stepper_btns = {}
                        with ui.row().classes("items-center gap-2 flex-wrap"):
                            ui.label("STEPPERS").classes("mono text-[11px] text-slate-400 mr-1")
                            for n in sorted(proto.STEPPERS):
                                b = ui.button(
                                    f"[{n}] {proto.STEPPERS[n]}: OFF",
                                    on_click=lambda _=None, nn=n: node.toggle_stepper(nn),
                                ).props("flat dense").classes("ctrl-btn mono")
                                stepper_btns[n] = b

                        # Camera & Verbose controls
                        with ui.row().classes("items-center gap-1.5"):
                            ui.label("CAM").classes("mono text-[11px] text-slate-400 mr-1")
                            ui.button(
                                "UP [u]", on_click=lambda: node.camera_servo("up")
                            ).props("flat dense").classes("ctrl-btn mono")
                            ui.button(
                                "STOP [j]", on_click=lambda: node.camera_servo("stop")
                            ).props("flat dense").classes("ctrl-btn mono")
                            ui.button(
                                "DN [n]", on_click=lambda: node.camera_servo("down")
                            ).props("flat dense").classes("ctrl-btn mono")
                            ui.button(
                                "VERBOSE [v]", on_click=node.toggle_verbose
                            ).props("flat dense").classes("ctrl-btn mono ml-2")

                    # Hardware-style E-STOP bar
                    with ui.row().classes("w-full px-3 pb-3 pt-1"):
                        ui.button(
                            "EMERGENCY STOP — HALT ALL ACTUATORS [SPACE]",
                            on_click=node.estop,
                        ).props("flat").classes(
                            "estop-btn w-full py-2 font-semibold tracking-wider mono text-xs"
                        )

                # ── Live Kinematic Mapping & Rate Calibration Drawer ─────────
                with ui.expansion(
                    "KINEMATIC CALIBRATION & URDF MAPPING (HOT-RELOADABLE)",
                    icon="tune",
                ).classes("panel w-full text-xs text-slate-300"):
                    with ui.column().classes("w-full p-3 gap-2 border-t border-slate-800"):
                        ui.label(
                            "Adjust wire-to-URDF joint assignment, direction polarity, and "
                            "deg/s integration rates without rebuilding Unity."
                        ).classes("text-[11px] text-slate-400")
                        with ui.element("div").classes(
                            "w-full grid grid-cols-2 sm:grid-cols-3 gap-2"
                        ):
                            for j in proto.JOINT_IDS:
                                with ui.row().classes(
                                    "items-center justify-between p-2 rounded "
                                    "bg-slate-950/60 border border-slate-800 gap-1"
                                ):
                                    ui.label(f"{j}").classes(
                                        "mono text-xs font-semibold text-sky-400 w-7"
                                    )
                                    ui.select(
                                        options=list(arm_sim.URDF_JOINTS),
                                        value=node.sim.mapping[j],
                                        on_change=lambda e, jj=j: node.sim.set_mapping(jj, e.value),
                                    ).props("dense borderless").classes("mono text-xs w-14")
                                    ui.number(
                                        value=node.sim.rates[j],
                                        min=1.0,
                                        max=180.0,
                                        step=5.0,
                                        format="%.0f",
                                        suffix="°/s",
                                        on_change=lambda e, jj=j: (
                                            node.sim.set_rate(jj, e.value or 0.0)
                                        ),
                                    ).props("dense borderless").classes("mono text-xs w-20")
                                    ui.button(
                                        "±",
                                        on_click=lambda _=None, jj=j: node.sim.set_sign(
                                            jj, -node.sim.signs[jj]
                                        ),
                                    ).props("flat dense").classes("ctrl-btn mono")

            # ══════════════════════════════════════════════════════════════════
            # RIGHT COLUMN (5 cols): Live Telemetry Strip Chart + Bus Inspector
            # ══════════════════════════════════════════════════════════════════
            with ui.column().classes("lg:col-span-5 w-full gap-3"):
                # ── Real-Time Telemetry Strip Chart ──────────────────────────
                with ui.column().classes("panel w-full gap-0"):
                    with ui.row().classes("panel-header w-full items-center justify-between"):
                        ui.label("REAL-TIME TELEMETRY STREAM (10 Hz / 10s WINDOW)")
                        with ui.row().classes("items-center gap-1.5"):
                            mode_vel_btn = ui.button(
                                "VEL",
                                on_click=lambda: _set_chart_mode("vel"),
                            ).props("flat dense").classes("ctrl-btn mono")
                            mode_pos_btn = ui.button(
                                "POSE (DEG)",
                                on_click=lambda: _set_chart_mode("pos"),
                            ).props("flat dense").classes("ctrl-btn mono")
                            pause_btn = ui.button(
                                "PAUSE",
                                on_click=lambda: _toggle_pause(),
                            ).props("flat dense").classes("ctrl-btn mono")
                            ui.button(
                                "CLEAR",
                                on_click=node.clear_telemetry,
                            ).props("flat dense").classes("ctrl-btn mono")

                    telem_chart = ui.echart(_build_echart_options(node.chart_mode)).classes(
                        "w-full h-56 px-1 py-1"
                    )

                    with ui.row().classes(
                        "w-full items-center justify-between px-3 py-1.5 "
                        "border-t border-slate-800/80 bg-slate-950/40 mono text-[11px] text-slate-400"
                    ):
                        csv_payload_lbl = ui.label("CSV -> q1..q6: 0.0000,0.0000,0.0000,0.0000,0.0000,0.0000")
                        samples_lbl = ui.label("SAMPLES: 0")

                # ── Raw Serial / Bus Frame Inspector ─────────────────────────
                with ui.column().classes("panel w-full gap-0"):
                    with ui.row().classes("panel-header w-full items-center justify-between"):
                        ui.label(f"BUS FRAME INSPECTOR & RAW TRANSMITTER (/{node.topic})")
                        toast_lbl = ui.label("").classes(
                            "mono text-[11px] text-sky-400 normal-case truncate max-w-[220px]"
                        )

                    with ui.column().classes("w-full p-3 gap-2"):
                        with ui.row().classes("w-full items-center gap-2"):
                            serial_in = ui.input(
                                placeholder="Transmit raw frame, e.g. S;0.70;0;0;0;0;0 or stepper1"
                            ).props("dense outlined dark").classes("grow mono text-xs")

                            def _send_serial():
                                node.send_raw(serial_in.value)
                                serial_in.value = ""

                            serial_in.on("keydown.enter", lambda _=None: _send_serial())
                            ui.button("TX FRAME", on_click=_send_serial).props(
                                "flat dense"
                            ).classes("ctrl-btn mono px-3")

                        log_area = ui.log(max_lines=200).classes(
                            "w-full h-44 mono text-[11px] bg-[#070a0e] text-slate-300 "
                            "border border-slate-800 rounded p-2"
                        )

    def _set_chart_mode(mode: str):
        node.chart_mode = mode
        opts = _build_echart_options(mode)
        telem_chart.options.clear()
        telem_chart.options.update(opts)
        telem_chart.update()

    def _toggle_pause():
        node.chart_paused = not node.chart_paused
        pause_btn.text = "RESUME" if node.chart_paused else "PAUSE"

    _last = {"loglen": 0}

    def tick():
        node.step_telemetry()

        # Header status & bus telemetry
        if node.estopped:
            estop_banner.text = "STATE: E-STOP"
            estop_banner.classes(
                replace="mono text-xs font-semibold px-2.5 py-0.5 rounded "
                "bg-red-950/80 text-red-300 border border-red-500/70"
            )
            estop_led.classes(
                replace="w-3 h-3 rounded-full bg-red-500 shadow-[0_0_10px_#ef4444]"
            )
        else:
            estop_banner.text = "STATE: ARMED"
            estop_banner.classes(
                replace="mono text-xs font-semibold px-2.5 py-0.5 rounded "
                "bg-emerald-950/70 text-emerald-300 border border-emerald-600/50"
            )
            estop_led.classes(
                replace="w-3 h-3 rounded-full bg-emerald-400 shadow-[0_0_8px_#34d399]"
            )

        cam_lbl.text = f"CAM: {node.camera.upper()}"
        vb_lbl.text = f"VERBOSE: {'ON' if node.verbose else 'OFF'}"
        bus_lbl.text = f"TOPIC /{node.topic}"
        rx_lbl.text = f"RX: {node.rx_count}"
        hz_lbl.text = f"RATE: {node.rx_rate_hz():.1f} Hz"

        # Speed scalar
        speed_lbl.text = f"{int(node.speed * 100)}%"
        if abs(float(speed_slider.value) - node.speed) > 1e-6:
            speed_slider.value = node.speed

        # Joint velocity bars + integrated angles
        deg_by_urdf = node.sim.angles_deg()
        for j, (neg_fill, pos_fill, vel_lbl, pose_lbl) in joint_rows.items():
            v = node.jv[j]
            pct = min(1.0, abs(v)) * 50.0
            if v < 0:
                neg_fill.style(f"width: {pct:.1f}%")
                pos_fill.style("width: 0%")
                vel_lbl.classes(replace="mono text-xs w-16 text-right text-amber-400 font-semibold")
            elif v > 0:
                neg_fill.style("width: 0%")
                pos_fill.style(f"width: {pct:.1f}%")
                vel_lbl.classes(replace="mono text-xs w-16 text-right text-emerald-400 font-semibold")
            else:
                neg_fill.style("width: 0%")
                pos_fill.style("width: 0%")
                vel_lbl.classes(replace="mono text-xs w-16 text-right text-slate-500")
            vel_lbl.text = f"{v:+.2f}"

            u = node.sim.mapping[j]
            deg = deg_by_urdf[u]
            sign_ch = "−" if node.sim.signs[j] < 0 else "+"
            clamp_mark = "!" if u in node.sim.clamped else " "
            pose_lbl.text = f"{u}({sign_ch}): {deg:+6.1f}°{clamp_mark}"
            if u in node.sim.clamped:
                pose_lbl.classes(replace="mono text-xs w-28 text-right text-amber-400 font-semibold")
            else:
                pose_lbl.classes(replace="mono text-xs w-28 text-right text-slate-300")

        # Steppers
        for n, b in stepper_btns.items():
            on = node.steppers[n]
            state_txt = "ON " if on else "OFF"
            b.text = f"{'●' if on else '○'} [{n}] {proto.STEPPERS[n]}: {state_txt}"
            if on:
                b.classes(
                    replace="ctrl-btn mono !border-sky-500 !bg-sky-950/60 !text-sky-200"
                )
            else:
                b.classes(replace="ctrl-btn mono")

        # Limits / collision status
        warns = proto.collision_warnings(None)
        if warns:
            collision_lbl.text = "⚠ CRUSH RISK: " + "; ".join(warns[:2])
            collision_lbl.classes(replace="mono text-[11px] text-red-400 normal-case")
        elif node.sim.clamped:
            clamped_list = ",".join(sorted(node.sim.clamped))
            collision_lbl.text = f"SOFT LIMIT CLAMP: {clamped_list}"
            collision_lbl.classes(replace="mono text-[11px] text-amber-400 normal-case")
        else:
            collision_lbl.text = "LIMITS / COLLISION: OK (OPEN-LOOP)"
            collision_lbl.classes(replace="mono text-[11px] text-emerald-400 normal-case")

        # Rolling strip chart update
        if not node.chart_paused:
            telem_chart.options["xAxis"]["data"] = list(node.telem_times)
            source = node.telem_vel if node.chart_mode == "vel" else node.telem_deg
            for idx, j in enumerate(proto.JOINT_IDS):
                telem_chart.options["series"][idx]["data"] = list(source[j])
            telem_chart.update()

        csv_payload_lbl.text = f"URDF q1..q6 (rad): {node.sim.angles_csv(precision=3)}"
        samples_lbl.text = f"SAMPLES: {len(node.session_rows)}"

        # Highlight active chart mode button
        if node.chart_mode == "vel":
            mode_vel_btn.classes(replace="ctrl-btn mono !border-sky-500 !text-sky-300")
            mode_pos_btn.classes(replace="ctrl-btn mono")
        else:
            mode_vel_btn.classes(replace="ctrl-btn mono")
            mode_pos_btn.classes(replace="ctrl-btn mono !border-sky-500 !text-sky-300")

        # Bus log
        if len(node.log) != _last["loglen"]:
            for line in node.log[_last["loglen"]:]:
                log_area.push(line)
            _last["loglen"] = len(node.log)

        toast_lbl.text = f">> {node.last_action}" if node.last_action else ""

    ui.timer(0.1, tick)


def _ros_spin():
    try:
        rclpy.spin(_node)
    except Exception:
        pass


def main(args=None):
    global _node
    demo = ("--demo" in sys.argv) or not _HAVE_ROS

    if demo:
        if not _HAVE_ROS and "--demo" not in sys.argv:
            print("[mservo_gui_web] ROS not found — starting standalone DEMO mode.")
        _node = DemoNode(os.environ.get("ARM_CMD_TOPIC", "arm_cmd"))
    else:
        rclpy.init(args=args)
        _node = MservoWebNode()
        threading.Thread(target=_ros_spin, daemon=True).start()

        def _shutdown():
            try:
                if rclpy.ok():
                    zero = String()
                    zero.data = proto.zero_all()
                    _node.pub.publish(zero)
                    _node.destroy_node()
                    rclpy.shutdown()
            except Exception:
                pass

        app.on_shutdown(_shutdown)

    ui.run(
        host=os.environ.get("MSERVO_WEB_HOST", "0.0.0.0"),
        port=int(os.environ.get("MSERVO_WEB_PORT", "8080")),
        title="MSERVO ARM TELEMETRY" + (" [SIM]" if demo else ""),
        reload=False,   # packaged entry point: no autoreload subprocess
        show=demo,      # auto-open a browser for local previews only
    )


if __name__ in {"__main__", "__mp_main__"}:
    main()
