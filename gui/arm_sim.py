#!/usr/bin/python3
"""
arm_sim — turn mirrored /arm_cmd velocities into joint angles for the 3D viewport.

The bus only carries *velocities* (`S;<TW>;<WP>;<WR>;<EE>;<SL>;<EL>;!`), and
m_router currently only logs the arm's `f;` position feedback instead of
republishing it. So nothing on /arm_cmd says where the arm actually *is*.
This module closes that gap the only way available today: it integrates the
commanded velocities over time into per-joint angles.

That makes it an OPEN-LOOP COMMAND MIRROR, not ground truth. It shows what the
arm was *told* to do. It will drift from the real arm, because:
  - only TW and WP have encoders, so nothing corrects the estimate;
  - SL and EL are linear actuators driving revolute joints, so a constant
    velocity multiplier is not a constant angular rate;
  - the arm may be stalled, e-stopped at the driver, or mechanically limited.
Label it as such wherever it is displayed. When m_router grows an `f;` topic,
`ArmSim.set_angles()` is the seam where real feedback replaces integration.

Angles are produced in the joint frame of `arm_urdf/urdf/uorover_ik_urdf.urdf`
(joints q1..q6), which has been verified to match the current UOR25 CAD to
~3 mm. The renderer consumes `angles_csv()`; it does no kinematics of its own.

Everything here is pure Python — no ROS, no NiceGUI, no renderer — so it can be
unit-tested on its own.
"""

import math
import xml.etree.ElementTree as ET

# Protocol import works both as an installed ROS package and when a sibling
# module is run directly from this directory for a standalone preview.
try:
    from robotic_arm_controls import mservo_protocol as proto
except ImportError:
    import mservo_protocol as proto

# URDF joint order. This is the order angles_csv() emits and the order the
# renderer must apply them in — it is NOT the wire order (see proto.JOINT_IDS).
URDF_JOINTS = ("q1", "q2", "q3", "q4", "q5", "q6")

# Default wire-joint -> URDF-joint mapping, inferred from the URDF geometry:
# q1 is the only axis at the base (tower yaw), q2 sits at the top of the
# shoulder column, q3 is 500 mm out along the lower arm (elbow), q4 a further
# 250 mm out (wrist pitch), q5 is the one `continuous` joint (wrist roll), and
# q6 carries the gripper link L7.
#
# UNCONFIRMED. The arm's physical joint mapping has a known parked remap task,
# so treat this as a starting guess: it is re-mappable at runtime via
# ArmSim.set_mapping() and needs no renderer rebuild to change.
DEFAULT_MAPPING = {
    "TW": "q1",
    "SL": "q2",
    "EL": "q3",
    "WP": "q4",
    "WR": "q5",
    "EE": "q6",
}

# Degrees per second at a velocity multiplier of 1.0. PLACEHOLDER VALUES chosen
# to look plausible in the viewport — nobody has measured the real rates yet.
# Tunable at runtime via ArmSim.set_rate().
DEFAULT_RATES_DEG_S = {
    "TW": 30.0,
    "SL": 20.0,
    "EL": 25.0,
    "WP": 40.0,
    "WR": 60.0,
    "EE": 45.0,
}

# Per-joint direction correction, applied on top of the commanded sign. Flipped
# from the GUI when a joint visibly moves the wrong way.
DEFAULT_SIGNS = {j: 1.0 for j in proto.JOINT_IDS}

# Joint travel limits, in radians, mirroring the URDF. `None` means continuous
# (q5 in the URDF has no <limit>). Refreshed from the real file by
# load_urdf_limits() when it can be found, so these defaults are only a
# fallback for standalone previews with no ROS workspace present.
DEFAULT_LIMITS = {
    "q1": (-3.1415, 3.1415),
    "q2": (-3.1415, 3.1415),
    "q3": (-3.1415, 3.1415),
    "q4": (-3.1415, 3.1415),
    "q5": None,
    "q6": (-3.1415, 3.1415),
}

# What an `S;` velocity field of this magnitude means as "full speed".
#
# The wire grammar is ambiguous here and this is a legacy inconsistency worth
# resolving upstream rather than papering over: mservo_protocol's docstring
# documents `S;1024;-1024;...`, while mservo_gui_web.jog() emits fractional
# multipliers (0.40 .. 1.00). Both can appear on /arm_cmd. Normalising by this
# constant and clamping to +/-1 keeps the viewport sane either way; set it to
# 1024.0 if your publishers use raw counts. The firmware is the authority on
# which is correct.
DEFAULT_FULL_SCALE = 1.0


def load_urdf_limits(path):
    """Read joint limits out of a URDF so they are not duplicated by hand.

    Returns a dict of joint name -> (lower, upper) in radians, or None for a
    joint declared `continuous`. Raises OSError/ParseError if `path` is unusable,
    so callers that treat the URDF as optional should catch those.
    """
    root = ET.parse(path).getroot()
    limits = {}
    for joint in root.findall('joint'):
        name = joint.get('name')
        if joint.get('type') == 'continuous':
            limits[name] = None
            continue
        node = joint.find('limit')
        if node is not None:
            limits[name] = (float(node.get('lower')), float(node.get('upper')))
    return limits


def wrap_angle(a):
    """Wrap an angle into (-pi, pi]. Used for joints with no travel limit."""
    return math.atan2(math.sin(a), math.cos(a))


class ArmSim:
    """Integrates commanded joint velocities into URDF joint angles.

    Hold one of these next to the GUI's mirrored bus state and call `step()`
    from the existing draw timer. It never touches the bus itself.
    """

    def __init__(self, mapping=None, rates_deg_s=None, limits=None,
                 full_scale=DEFAULT_FULL_SCALE):
        """Build a simulator. All tables default to the module-level defaults."""
        self.mapping = dict(mapping or DEFAULT_MAPPING)
        self.rates = dict(rates_deg_s or DEFAULT_RATES_DEG_S)
        self.signs = dict(DEFAULT_SIGNS)
        self.limits = dict(limits or DEFAULT_LIMITS)
        self.full_scale = float(full_scale)
        self.angles = {j: 0.0 for j in URDF_JOINTS}
        self.clamped = set()

    # ── Configuration (live-tunable; no renderer rebuild needed) ─────────────

    def set_mapping(self, wire_id, urdf_joint):
        """Point a wire joint (TW/WP/...) at a different URDF joint (q1..q6)."""
        if wire_id not in proto.JOINT_IDS:
            raise ValueError(f'unknown wire joint {wire_id!r}, expected one of {proto.JOINT_IDS}')
        if urdf_joint not in URDF_JOINTS:
            raise ValueError(f'unknown URDF joint {urdf_joint!r}, expected one of {URDF_JOINTS}')
        self.mapping[wire_id] = urdf_joint

    def set_rate(self, wire_id, deg_per_sec):
        """Set the degrees/second a velocity multiplier of 1.0 corresponds to."""
        self.rates[wire_id] = float(deg_per_sec)

    def set_sign(self, wire_id, sign):
        """Flip a joint's direction. `sign` is coerced to +1.0 or -1.0."""
        self.signs[wire_id] = 1.0 if float(sign) >= 0 else -1.0

    def apply_urdf_limits(self, path):
        """Refresh travel limits from a URDF file, ignoring joints it omits."""
        for name, lim in load_urdf_limits(path).items():
            if name in self.limits:
                self.limits[name] = lim

    # ── State ────────────────────────────────────────────────────────────────

    def zero_positions(self):
        """Reset every angle to zero — the viewport's response to `set0;!`."""
        for j in self.angles:
            self.angles[j] = 0.0
        self.clamped.clear()

    def set_angles(self, angles):
        """Overwrite angles directly, in radians, keyed by URDF joint name.

        This is the seam for real hardware: once m_router republishes the arm's
        `f;` encoder frames, feed them through here instead of integrating.
        """
        for name, value in angles.items():
            if name in self.angles:
                self.angles[name] = float(value)

    # ── Integration ──────────────────────────────────────────────────────────

    def _normalized(self, value):
        """Scale a raw `S;` field to a multiplier in [-1, 1]."""
        if self.full_scale <= 0:
            return 0.0
        return max(-1.0, min(1.0, float(value) / self.full_scale))

    def step(self, velocities, dt):
        """Advance every joint by `dt` seconds at the given commanded velocities.

        `velocities` maps wire joint id -> raw `S;` field value (the GUI's
        `MservoState.jv` is exactly this shape). Unknown ids are ignored, and
        missing ids are treated as zero. Returns the new angle dict.
        """
        if dt <= 0:
            return dict(self.angles)

        self.clamped.clear()
        for wire_id in proto.JOINT_IDS:
            target = self.mapping.get(wire_id)
            if target is None:
                continue
            rate = math.radians(self.rates.get(wire_id, 0.0))
            delta = self._normalized(velocities.get(wire_id, 0.0)) * rate * dt
            if delta == 0.0:
                continue

            angle = self.angles[target] + self.signs.get(wire_id, 1.0) * delta
            limit = self.limits.get(target)
            if limit is None:
                angle = wrap_angle(angle)
            else:
                lower, upper = limit
                if angle < lower or angle > upper:
                    self.clamped.add(target)
                angle = max(lower, min(upper, angle))
            self.angles[target] = angle

        return dict(self.angles)

    # ── Output ───────────────────────────────────────────────────────────────

    def angles_csv(self, precision=4):
        """Serialise angles as comma-separated radians in q1..q6 order.

        This is the entire renderer contract: six numbers, one string. Compare
        successive results to decide whether the viewport needs an update.
        """
        return ','.join(f'{self.angles[j]:.{precision}f}' for j in URDF_JOINTS)

    def angles_deg(self):
        """Angles in degrees keyed by URDF joint name, for display and debugging."""
        return {j: math.degrees(a) for j, a in self.angles.items()}

    def describe(self):
        """One human-readable line per joint: wire id, URDF joint, angle, rate."""
        rows = []
        for wire_id in proto.JOINT_IDS:
            target = self.mapping.get(wire_id, '-')
            angle = math.degrees(self.angles.get(target, 0.0))
            flag = ' (at limit)' if target in self.clamped else ''
            rows.append(f'{wire_id} -> {target}  {angle:+7.2f} deg  '
                        f'@{self.rates.get(wire_id, 0.0):g} deg/s{flag}')
        return rows
