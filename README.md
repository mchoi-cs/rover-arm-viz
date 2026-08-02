# rover-arm-viz

A live 3D viewport for the UOR rover's robotic arm, embedded in the existing
NiceGUI web dashboard, so the arm's motion can be demonstrated without the
physical arm, the Arduino, or a running ROS graph.

This is a **personal sandbox repo**. It holds the Unity project, the Blender
sources, the published WebGL build, and a working copy of the GUI code. See
[Relationship to `rover_workspace`](#relationship-to-rover_workspace) below —
that section matters, please read it before editing anything under `gui/`.

## Why this exists

The arm's command bus (`/arm_cmd`) only carries **velocities**:

```
S;<TW>;<WP>;<WR>;<EE>;<SL>;<EL>;!
```

and `m_router` currently only *logs* the arm's `f;` position feedback rather
than republishing it. So nothing on the bus says where the arm actually is.
The existing dashboard reflects this honestly: its joint bars show commanded
velocity, and hold at (say) 70% indefinitely while a joint is jogged.

`arm_sim.py` closes that gap by integrating commanded velocity into joint
angles over time, and the viewport renders those angles.

**This makes the viewport an open-loop command mirror, not ground truth.** It
shows what the arm was *told* to do. It will drift from reality, because only
TW and WP have encoders, SL and EL are linear actuators driving revolute joints
(so constant velocity is not constant angular rate), and the arm may be stalled
or limited without the mirror knowing. Label it as such wherever it is shown.

## Layout

| Path       | Contents                                                            |
| ---------- | ------------------------------------------------------------------- |
| `gui/`     | Working copy of the web + terminal GUI and the joint integrator      |
| `unity/`   | Unity project — URDF-imported arm rig and the `ArmRig` driver script |
| `blender/` | `.blend` sources for the rig and decimated visual meshes (Git LFS)   |
| `webgl/`   | Published WebGL build, the artifact the dashboard serves (Git LFS)   |
| `docs/`    | Verification results                                                 |
| `tools/`   | One-off scripts used to verify the URDF against the CAD              |

## Architecture

Four layers, each testable without the others:

1. **`gui/arm_sim.py`** — pure Python. Integrates velocities into six joint
   angles, applies the URDF travel limits, emits them as a CSV string.
   No ROS, no NiceGUI, no renderer.
2. **Unity `ArmRig.SetJoints(string csv)`** — a dumb renderer. Receives six
   radians, writes six local rotations. Knows nothing about the protocol.
3. **Transport** — the dashboard serves the WebGL build same-origin and calls
   `unityInstance.SendMessage(...)` over the NiceGUI browser connection. No
   second server, no extra port, no ROS-TCP-Connector.
4. **`gui/mservo_gui_web.py`** — the viewport panel and the existing 10 Hz tick.

The reason the split falls this way: a Unity WebGL rebuild takes minutes, so
anything we expect to *tune* (joint mapping, velocity scale, direction signs)
lives in Python where it stays hot-reloadable. Unity only gets rebuilt when the
model itself changes.

## Verification

The rig was not built by hand. `rover_workspace/src/arm_urdf/` already contains
a SolidWorks-exported URDF with 7 links and 6 joints, and it was confirmed to
still match the current UOR25 CAD export before any of this was built.

Method: the OBJ and the URDF share neither a world origin nor an up-axis, so
`tools/fit3.py` solves for the base placement and all six joint angles together,
then measures each link's surface against the CAD.

| Link | Median error | Link | Median error |
| ---- | ------------ | ---- | ------------ |
| L1   | 1.8 mm       | L5   | 3.4 mm       |
| L2   | 2.1 mm       | L6   | 5.3 mm       |
| L3   | 2.8 mm       | L7   | 2.5 mm       |
| L4   | 3.3 mm       |      |              |

Overall median 2.7 mm, RMS 8.8 mm, on an arm roughly 900 mm extended — that is
tessellation-level agreement. **The URDF is current.**

![URDF registered onto CAD](docs/overlay.png)

Colours are URDF links, grey is the CAD. The only grey left uncovered is the
pedestal below the mounting plate, which the URDF does not model and which does
not move.

The CAD is posed at roughly q1 −4°, q2 +26°, q3 +130°, q4 +28°, q5 −22°,
q6 −50°. Unity's URDF Importer will drop the arm in at *zero* pose, which looks
nothing like the CAD screenshot. That is expected.

`tools/` scripts contain absolute paths to a local checkout and need their
path constants edited before they will run elsewhere.

## Integrator behaviour

`tools/demo_trace.py` replays a keystroke sequence through the real protocol
functions and the same loopback the dashboard's `--demo` mode uses:

![arm_sim trace](docs/trace.png)

Joints ramp while a velocity is on the bus, hold when zeroed, and freeze on
e-stop.

## Running the dashboard with no arm and no ROS

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r gui/requirements.txt
cd gui && python3 mservo_gui_web.py --demo
```

Then open <http://localhost:8080>. Tested on NiceGUI 3.6.1.

Keyboard: lowercase jogs negative, uppercase positive — `a` tower, `s` wrist
pitch, `d` wrist roll, `f` end effector, `g` shoulder, `h` elbow. `0` zero
velocities, `SPACE` e-stop, `1`–`4` steppers, `k` set0, `v` verbose, arrow
up/down speed.

Tests:

```bash
pip install pytest && python3 -m pytest gui/test_arm_sim.py -q
```

## Known-unresolved

These are guesses or open questions, not settled facts:

- **Joint mapping.** `q1`=TW, `q2`=SL, `q3`=EL, `q4`=WP, `q5`=WR, `q6`=EE is
  inferred from URDF geometry, not confirmed against the firmware. The arm has
  a known parked remap task. Re-mappable at runtime via `ArmSim.set_mapping()`.
- **Velocity scale.** The degrees/second that a multiplier of 1.0 represents has
  never been measured. Current values are placeholders that merely look
  plausible. Tune with `ArmSim.set_rate()`.
- **Velocity units are inconsistent on the bus.** `mservo_protocol`'s docstring
  documents `S;1024;-1024;...`, but `mservo_gui_web.jog()` emits fractional
  multipliers (0.40–1.00). Both can appear on `/arm_cmd`. `arm_sim` normalises
  by a configurable `full_scale` and clamps to ±1 so a stray `S;1024` renders as
  full speed rather than 1024× too fast. **The underlying inconsistency is not
  fixed** — it affects the real arm, not just the viewport, and the firmware is
  the authority on which convention is correct.
- **Gripper.** `q6` drives a single link (`L7`); the model has one jaw, not two.

## Relationship to `rover_workspace`

`gui/` is a **copy**, not the canonical source. The real home for that code is:

```
rover_workspace/src/robotic_arm_controls/robotic_arm_controls/
rover_workspace/src/robotic_arm_controls/test/
```

Two copies of the same file will drift. The convention to avoid that:

- Iterate here while the viewport is experimental.
- Port finished work back to `rover_workspace` as a reviewable change.
- Once it is upstream, `rover_workspace` becomes canonical and this copy is a
  read-only mirror refreshed from it.

Never edit both sides in the same sitting.

`unity/`, `blender/`, and `webgl/` stay here permanently. They are large binary
artifacts that do not belong in the ROS workspace, and the dashboard reads the
build path from an environment variable so it degrades to a placeholder card
when the build is absent. A teammate who clones `rover_workspace` without this
repo still gets a working dashboard.

## Git LFS

Binary assets are LFS-tracked (see `.gitattributes`). Install it before cloning
or committing, or raw bytes end up in history and need a rewrite to remove:

```bash
brew install git-lfs && git lfs install
```
