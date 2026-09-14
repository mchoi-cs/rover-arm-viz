# rover-arm-viz

Operator GUIs + open-loop 3D viewport for the **UOR25 rover arm** — joint-space velocity teleop from a laptop (or over SSH) down to an Arduino Mega.

![Demo: NiceGUI web dashboard jogging joints (no ROS)](docs/demo.gif)

**Try without hardware or ROS:**

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r gui/requirements.txt
cd gui && python3 mservo_gui_web.py --demo
# → http://localhost:8080
```

> Open-loop command mirror, not ground truth: the viewport shows what the arm was *told* to do. Real feedback is incomplete on the bus today (only some joints have encoders; `m_router` mostly logs `f;` frames).

**Related:** browser kinematics twin → [robotic-arm-simulator](https://github.com/mchoi-cs/robotic-arm-simulator) (three.js + Blender armature).

---

## What this is

The arm’s command bus (`/arm_cmd`) carries **velocities**, not poses:

```
S;<TW>;<WP>;<WR>;<EE>;<SL>;<EL>;!
```

This repo packages:

| Piece | Role |
| --- | --- |
| `gui/mservo_protocol.py` | Single source of truth for the wire grammar (pure Python) |
| `gui/mservo_gui_term.py` | Full-redraw terminal operator UI (ROS 2) |
| `gui/mservo_gui_web.py` | NiceGUI browser dashboard (+ `--demo` loopback) |
| `gui/arm_sim.py` | Integrates commanded velocities → joint angles for the viewport |
| `gui/m_router.py` | `/arm_cmd` → serial → Arduino Mega |
| `unity/` `blender/` `webgl/` | Rig + published WebGL build the dashboard can serve |
| `tools/` `docs/` | URDF↔CAD verification (~2.7 mm median) |

This is a **personal sandbox**. `gui/` is a working copy of code that also lives under `rover_workspace` — see [Relationship to rover_workspace](#relationship-to-rover_workspace) before editing both.

## Architecture

```
GUI (term | web) ──publish──> /arm_cmd ──> m_router ──serial──> Arduino Mega
        ^                        |
        └──── subscribe (mirror) ┘

demo mode: same GUI, local loopback bus, no ROS / no arm
```

Four layers, each testable alone:

1. **`arm_sim.py`** — pure Python integrator (limits, mapping, rates)
2. **Unity `ArmRig.SetJoints`** — dumb renderer (six radians → six rotations)
3. **Transport** — NiceGUI serves WebGL same-origin; `SendMessage(...)` (no extra port)
4. **`mservo_gui_web.py`** — dashboard + 10 Hz tick

Tune mapping/scale in Python (hot-reloadable). Rebuild Unity only when the model changes.

![URDF registered onto CAD](docs/overlay.png)

![arm_sim command trace](docs/trace.png)

## Quick start

### Web dashboard (demo, no ROS/arm)

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r gui/requirements.txt
cd gui && python3 mservo_gui_web.py --demo
```

Open <http://localhost:8080>. Tested on NiceGUI 3.6.1+.

### Tests

```bash
pip install pytest && python3 -m pytest gui/test_arm_sim.py -q
```

### Keyboard (web + term)

| Keys | Joint |
| --- | --- |
| `a` / `A` | TW tower |
| `s` / `S` | WP wrist pitch |
| `d` / `D` | WR wrist roll |
| `f` / `F` | EE end effector |
| `g` / `G` | SL shoulder |
| `h` / `H` | EL elbow |
| `0` | zero velocities |
| `SPACE` | e-stop |
| `1`–`4` | stepper enables |
| `↑` / `↓` | speed |

Lowercase = negative direction, uppercase = positive.

### Real ROS (on the rover stack)

```bash
ros2 run robotic_arm_controls mservo_gui_web
ros2 run robotic_arm_controls mservo_gui_term
```

Canonical package path (when upstream):  
`rover_workspace/src/robotic_arm_controls/...`

Optional:

```bash
export MSERVO_UNITY_BUILD=/path/to/rover-arm-viz/webgl
```

## Layout

| Path | Contents |
| --- | --- |
| `gui/` | Protocol, term GUI, web GUI, integrator, router, tests |
| `unity/` | URDF-imported arm rig + `ArmRig` driver |
| `blender/` | `.blend` sources (Git LFS) |
| `webgl/` | Published WebGL build for the dashboard (Git LFS) |
| `docs/` | Verification images |
| `tools/` | URDF↔CAD fit / overlay scripts |

## Verification

The URDF was checked against the current UOR25 CAD (not hand-eyeballed).  
`tools/fit3.py` solves base placement + six joint angles, then measures link surfaces.

| Link | Median error | Link | Median error |
| --- | --- | --- | --- |
| L1 | 1.8 mm | L5 | 3.4 mm |
| L2 | 2.1 mm | L6 | 5.3 mm |
| L3 | 2.8 mm | L7 | 2.5 mm |
| L4 | 3.3 mm | | |

Overall median **2.7 mm**, RMS 8.8 mm, on an ~900 mm extended arm — tessellation-level agreement. **The URDF is current.**

See `docs/overlay.png`, `docs/compare.png`, `docs/trace.png`.  
`tools/` scripts may contain absolute paths; edit constants before running elsewhere.

## Known-unresolved

Honest gaps (not settled):

- **Joint mapping** — `q1`=TW … `q6`=EE inferred from URDF geometry; firmware remap task still parked. Runtime: `ArmSim.set_mapping()`.
- **Velocity scale** — deg/s for multiplier `1.0` never measured on hardware. Tune: `ArmSim.set_rate()`.
- **Velocity units on the bus** — docs mention `S;1024;...` style, GUI jogs emit fractional multipliers; both can appear. `arm_sim` normalises/clamps; firmware is authority.
- **Gripper** — `q6` drives one jaw link (`L7`), not two.

## Relationship to `rover_workspace`

`gui/` is a **copy**, not the canonical ROS package source:

```
rover_workspace/src/robotic_arm_controls/robotic_arm_controls/
rover_workspace/src/robotic_arm_controls/test/
```

Convention:

- Iterate here while the viewport / demo path is experimental
- Port finished work back to `rover_workspace` as a reviewable change
- Then treat workspace as canonical; refresh this mirror from it

Never edit both sides in the same sitting.

`unity/`, `blender/`, and `webgl/` stay here permanently (large binaries; dashboard degrades to a placeholder if the WebGL build is missing).

## Git LFS

Binary assets are LFS-tracked (`.gitattributes`). Before clone/commit:

```bash
brew install git-lfs && git lfs install
```
