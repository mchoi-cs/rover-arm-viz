#!/usr/bin/python3
"""
MSERVO GUI — web edition (proof of concept).

A NiceGUI browser dashboard for the manual joint-space arm. Normally it is a real
ROS 2 node: it publishes std_msgs/String on /arm_cmd (m_router forwards to the arm
Mega over serial) and subscribes to the SAME topic so the display mirrors every
frame on the bus — its own commands plus ik_joy_controls / ik_keyboard_controls.

It also has a standalone DEMO mode (--demo, or automatic when ROS isn't
importable) that runs the identical UI with a local loopback "bus" and NO ROS —
so you can preview/demo the exact interface on any laptop with just NiceGUI, no
arm and no ROS required.

This is the web counterpart to mservo_gui_term.py and shares the exact same wire
grammar via mservo_protocol, so the terminal GUI, this web GUI, and the firmware
never drift apart. v1 is MIRROR-ONLY: it reflects commanded state, it does NOT
read back real hardware feedback (m_router only logs the arm's f;/g; frames
today — republishing those as a topic is the prerequisite for live positions and
for a 3D view).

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

# Protocol import works both as an installed ROS package and when the file is run
# directly from its own directory for a standalone preview.
try:
    from robotic_arm_controls import mservo_protocol as proto
except ImportError:
    import mservo_protocol as proto

# joint id -> the lowercase jog key (uppercase of the same key = +direction)
JOINT_KEYS = {"a": "TW", "s": "WP", "d": "WR", "f": "EE", "g": "SL", "h": "EL"}
# Human-readable names shown in the UI. Wire ids stay TW/WP/WR/EE/SL/EL to match
# the firmware Joint_ID enum; only these display labels change if the physical
# mapping is ever corrected (see the parked remap task).
JOINT_LABELS = {
    "TW": "Tower",
    "WP": "Wrist pitch",
    "WR": "Wrist roll",
    "EE": "End effector",
    "SL": "Shoulder",
    "EL": "Elbow",
}
SPEED_MIN, SPEED_MAX, SPEED_STEP = 0.4, 1.0, 0.1


class MservoState:
    """ROS-agnostic state + command logic. Subclasses implement _emit() to put a
    frame on the wire (real ROS publish, or a local loopback in demo mode)."""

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
        self.log = []            # newest last
        self.last_action = ""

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
                  f"{JOINT_LABELS[joint]} -> {'MAX' if sign > 0 else 'MIN'}")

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

    # ── Bus mirroring ────────────────────────────────────────────────────────

    def _ingest(self, frame: str):
        """Reflect one frame seen on the bus (our echo + external publishers)."""
        self.rx_count += 1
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


@ui.page("/")
def index():
    node = _node
    ui.keyboard(on_key=_handle_key)
    ui.colors(primary="#2b6cb0")

    with ui.column().classes("w-full max-w-3xl mx-auto gap-3 p-4"):
        # ── Header ────────────────────────────────────────────────────────────
        with ui.card().classes("w-full"):
            with ui.row().classes("w-full items-center justify-between"):
                with ui.row().classes("items-center gap-2"):
                    ui.label("MSERVO ARM GUI — web").classes("text-2xl font-bold")
                    if node.demo:
                        ui.badge("DEMO — no ROS", color="orange").classes("p-2")
                estop_banner = ui.badge("ARMED", color="green").classes("text-base p-2")
            with ui.row().classes("gap-6 text-sm text-gray-600"):
                cam_lbl = ui.label("Cam: STOP")
                vb_lbl = ui.label("Verbose: OFF")
                bus_lbl = ui.label(f"Bus /{node.topic}  rx: 0")

        # ── Speed ─────────────────────────────────────────────────────────────
        with ui.card().classes("w-full"):
            with ui.row().classes("w-full items-center gap-4"):
                ui.label("Speed").classes("font-medium w-16")
                speed_slider = ui.slider(
                    min=SPEED_MIN, max=SPEED_MAX, step=SPEED_STEP, value=node.speed,
                ).props("label-always").classes("grow").on(
                    "update:model-value", lambda e: node.set_speed(float(e.args))
                )
                speed_lbl = ui.label(f"{int(node.speed * 100)}%").classes("w-14 text-right")

        # ── Joints ────────────────────────────────────────────────────────────
        joint_rows = {}
        with ui.card().classes("w-full"):
            ui.label("Joints").classes("font-medium")
            for j in proto.JOINT_IDS:
                with ui.row().classes("w-full items-center gap-3 flex-nowrap"):
                    ui.label(f"{JOINT_LABELS[j]}").classes("w-28")
                    ui.label(f"({j})").classes("w-10 text-xs text-gray-400")
                    ui.button("−", on_click=lambda _=None, jj=j: node.jog(jj, -1)) \
                        .props("dense round color=red")
                    bar = ui.linear_progress(value=0.0, show_value=False) \
                        .classes("grow").props("rounded size=18px")
                    ui.button("+", on_click=lambda _=None, jj=j: node.jog(jj, +1)) \
                        .props("dense round color=green")
                    val = ui.label("+0.00").classes("w-16 text-right font-mono")
                    joint_rows[j] = (bar, val)
            with ui.row().classes("w-full justify-end"):
                ui.button("ZERO velocities", on_click=node.zero_velocities).props("outline")

        # ── Steppers ──────────────────────────────────────────────────────────
        stepper_btns = {}
        with ui.card().classes("w-full"):
            ui.label("Stepper drivers").classes("font-medium")
            with ui.row().classes("gap-3"):
                for n in sorted(proto.STEPPERS):
                    b = ui.button(
                        f"{n}: {proto.STEPPERS[n]}",
                        on_click=lambda _=None, nn=n: node.toggle_stepper(nn),
                    ).props("outline")
                    stepper_btns[n] = b

        # ── Collision watch (STUB) ────────────────────────────────────────────
        with ui.card().classes("w-full"):
            collision_lbl = ui.label("Collision watch: OK  (stub — needs encoder data)") \
                .classes("font-medium text-gray-500")

        # ── Camera + safety ───────────────────────────────────────────────────
        with ui.card().classes("w-full"):
            with ui.row().classes("w-full items-center gap-3"):
                ui.label("Camera").classes("w-20")
                ui.button("Up", on_click=lambda: node.camera_servo("up")).props("outline")
                ui.button("Stop", on_click=lambda: node.camera_servo("stop")).props("outline")
                ui.button("Down", on_click=lambda: node.camera_servo("down")).props("outline")
                ui.space()
                ui.button("verbose", on_click=node.toggle_verbose).props("outline")
                ui.button("set0", on_click=node.set0).props("outline")
            ui.button("E-STOP", on_click=node.estop) \
                .props("color=red").classes("w-full text-lg font-bold")

        # ── Serial command box ────────────────────────────────────────────────
        with ui.card().classes("w-full"):
            ui.label("Serial command (sent straight to /arm_cmd)").classes("font-medium")
            with ui.row().classes("w-full items-center gap-2"):
                serial_in = ui.input(placeholder="e.g. S;1024;0;0;0;0;0  or  stepper1") \
                    .classes("grow font-mono")

                def _send_serial():
                    node.send_raw(serial_in.value)
                    serial_in.value = ""

                serial_in.on("keydown.enter", lambda _=None: _send_serial())
                ui.button("Send", on_click=_send_serial)

        # ── Command log ───────────────────────────────────────────────────────
        with ui.card().classes("w-full"):
            ui.label("Bus log (/arm_cmd)").classes("font-medium")
            log_area = ui.log(max_lines=200).classes("w-full h-40 font-mono text-xs")
        toast_lbl = ui.label().classes("text-sm text-blue-700")

    _last = {"loglen": 0}

    def tick():
        if node.estopped:
            estop_banner.text = "E-STOP"
            estop_banner.props("color=red")
        else:
            estop_banner.text = "ARMED"
            estop_banner.props("color=green")

        cam_lbl.text = f"Cam: {node.camera.upper()}"
        vb_lbl.text = f"Verbose: {'ON' if node.verbose else 'OFF'}"
        bus_lbl.text = f"Bus /{node.topic}  rx: {node.rx_count}"

        speed_lbl.text = f"{int(node.speed * 100)}%"
        if abs(float(speed_slider.value) - node.speed) > 1e-6:
            speed_slider.value = node.speed

        for j, (bar, val) in joint_rows.items():
            v = node.jv[j]
            bar.value = min(1.0, abs(v))
            bar.props(f"color={'green' if v > 0 else 'red' if v < 0 else 'grey'}")
            val.text = f"{v:+.2f}"

        for n, b in stepper_btns.items():
            on = node.steppers[n]
            b.props(f"color={'primary' if on else 'grey'} {'' if on else 'outline'}")
            b.text = f"{'●' if on else '○'} {n}: {proto.STEPPERS[n]}"

        warns = proto.collision_warnings(None)
        if warns:
            collision_lbl.text = "⚠ CRUSH RISK: " + "; ".join(warns[:2])
            collision_lbl.classes(replace="font-medium text-red-600")
        else:
            collision_lbl.text = "Collision watch: OK  (stub — needs encoder data)"
            collision_lbl.classes(replace="font-medium text-gray-500")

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
        title="MSERVO ARM GUI" + (" (DEMO)" if demo else ""),
        reload=False,   # packaged entry point: no autoreload subprocess
        show=demo,      # auto-open a browser for local previews only
    )


if __name__ in {"__main__", "__mp_main__"}:
    main()
