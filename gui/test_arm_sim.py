"""Unit tests for arm_sim — no ROS, no NiceGUI, no renderer required."""

import math
from pathlib import Path

import pytest

# Works as an installed ROS package, and also when this file sits alongside the
# modules it tests (the rover-arm-viz working copy keeps them in one flat dir).
try:
    from robotic_arm_controls import arm_sim, mservo_protocol as proto
except ImportError:
    import arm_sim
    import mservo_protocol as proto

_HERE = Path(__file__).resolve()
URDF_CANDIDATES = (
    _HERE.parents[2] / 'arm_urdf' / 'urdf' / 'uorover_ik_urdf.urdf',
    _HERE.parents[1] / 'arm_urdf' / 'urdf' / 'uorover_ik_urdf.urdf',
)
URDF_PATH = next((p for p in URDF_CANDIDATES if p.exists()), URDF_CANDIDATES[0])


def velocities(**kwargs):
    """Build a full velocity dict, defaulting every unnamed joint to zero."""
    vals = {j: 0.0 for j in proto.JOINT_IDS}
    vals.update(kwargs)
    return vals


# ── Configuration sanity ─────────────────────────────────────────────────────

def test_default_mapping_is_a_bijection():
    assert set(arm_sim.DEFAULT_MAPPING) == set(proto.JOINT_IDS)
    assert sorted(arm_sim.DEFAULT_MAPPING.values()) == sorted(arm_sim.URDF_JOINTS)


def test_every_wire_joint_has_a_rate():
    assert set(arm_sim.DEFAULT_RATES_DEG_S) == set(proto.JOINT_IDS)


def test_defaults_match_the_real_urdf():
    """Guard against the hardcoded fallback limits drifting from arm_urdf."""
    if not URDF_PATH.exists():
        pytest.skip(f'{URDF_PATH} not present')
    limits = arm_sim.load_urdf_limits(URDF_PATH)
    for joint, expected in arm_sim.DEFAULT_LIMITS.items():
        assert joint in limits, f'{joint} missing from URDF'
        if expected is None:
            assert limits[joint] is None, f'{joint} is no longer continuous'
        else:
            assert limits[joint] == pytest.approx(expected, abs=1e-6)


# ── Integration ──────────────────────────────────────────────────────────────

def test_zero_velocity_does_not_move():
    sim = arm_sim.ArmSim()
    sim.step(velocities(), 1.0)
    assert sim.angles_csv() == '0.0000,0.0000,0.0000,0.0000,0.0000,0.0000'


def test_constant_velocity_integrates_to_rate_times_time():
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1.0), 2.0)
    expected = arm_sim.DEFAULT_RATES_DEG_S['TW'] * 2.0
    assert sim.angles_deg()['q1'] == pytest.approx(expected)


def test_half_speed_covers_half_the_angle():
    full, half = arm_sim.ArmSim(), arm_sim.ArmSim()
    full.step(velocities(SL=1.0), 1.0)
    half.step(velocities(SL=0.5), 1.0)
    assert half.angles['q2'] == pytest.approx(full.angles['q2'] / 2)


def test_integration_accumulates_across_steps():
    one, many = arm_sim.ArmSim(), arm_sim.ArmSim()
    one.step(velocities(EL=1.0), 1.0)
    for _ in range(10):
        many.step(velocities(EL=1.0), 0.1)
    assert many.angles['q3'] == pytest.approx(one.angles['q3'])


def test_negative_velocity_reverses():
    sim = arm_sim.ArmSim()
    sim.step(velocities(WP=-1.0), 1.0)
    assert sim.angles['q4'] < 0


def test_non_positive_dt_is_a_no_op():
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1.0), 0.0)
    sim.step(velocities(TW=1.0), -0.5)
    assert sim.angles['q1'] == 0.0


def test_missing_and_unknown_joints_are_tolerated():
    sim = arm_sim.ArmSim()
    sim.step({'TW': 1.0, 'NOPE': 5.0}, 1.0)
    assert sim.angles['q1'] != 0.0
    assert sim.angles['q2'] == 0.0


# ── Velocity scaling ─────────────────────────────────────────────────────────

def test_raw_counts_clamp_instead_of_flinging_the_arm():
    """A publisher using S;1024 must not spin the model 1024x too fast."""
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1024.0), 1.0)
    assert sim.angles_deg()['q1'] == pytest.approx(arm_sim.DEFAULT_RATES_DEG_S['TW'])


def test_full_scale_rescales_raw_counts():
    sim = arm_sim.ArmSim(full_scale=1024.0)
    sim.step(velocities(TW=512.0), 1.0)
    assert sim.angles_deg()['q1'] == pytest.approx(arm_sim.DEFAULT_RATES_DEG_S['TW'] / 2)


# ── Limits ───────────────────────────────────────────────────────────────────

def test_limited_joint_clamps_and_reports():
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1.0), 3600.0)
    lower, upper = arm_sim.DEFAULT_LIMITS['q1']
    assert sim.angles['q1'] == pytest.approx(upper)
    assert 'q1' in sim.clamped


def test_continuous_joint_wraps_instead_of_clamping():
    sim = arm_sim.ArmSim()
    sim.step(velocities(WR=1.0), 3600.0)
    assert -math.pi < sim.angles['q5'] <= math.pi
    assert 'q5' not in sim.clamped


def test_clamped_set_clears_when_a_joint_comes_off_its_limit():
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1.0), 3600.0)
    assert sim.clamped
    sim.step(velocities(TW=-1.0), 0.1)
    assert not sim.clamped


# ── Live retuning ────────────────────────────────────────────────────────────

def test_remapping_moves_a_different_joint():
    sim = arm_sim.ArmSim()
    sim.set_mapping('TW', 'q3')
    sim.set_mapping('EL', 'q1')
    sim.step(velocities(TW=1.0), 1.0)
    assert sim.angles['q3'] != 0.0
    assert sim.angles['q1'] == 0.0


def test_rejects_nonsense_mappings():
    sim = arm_sim.ArmSim()
    with pytest.raises(ValueError):
        sim.set_mapping('ZZ', 'q1')
    with pytest.raises(ValueError):
        sim.set_mapping('TW', 'q9')


def test_sign_flip_reverses_direction():
    sim = arm_sim.ArmSim()
    sim.set_sign('TW', -1)
    sim.step(velocities(TW=1.0), 1.0)
    assert sim.angles['q1'] < 0


def test_rate_change_takes_effect_immediately():
    sim = arm_sim.ArmSim()
    sim.set_rate('TW', 10.0)
    sim.step(velocities(TW=1.0), 1.0)
    assert sim.angles_deg()['q1'] == pytest.approx(10.0)


# ── State handling ───────────────────────────────────────────────────────────

def test_zero_positions_resets_everything():
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1.0, SL=1.0), 1.0)
    sim.zero_positions()
    assert sim.angles_csv() == '0.0000,0.0000,0.0000,0.0000,0.0000,0.0000'


def test_set_angles_overrides_integration():
    """The seam where real encoder feedback will replace dead reckoning."""
    sim = arm_sim.ArmSim()
    sim.set_angles({'q1': 0.5, 'q9': 99.0})
    assert sim.angles['q1'] == 0.5
    assert 'q9' not in sim.angles


# ── Renderer contract ────────────────────────────────────────────────────────

def test_csv_is_six_floats_in_urdf_order():
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1.0), 1.0)
    fields = sim.angles_csv().split(',')
    assert len(fields) == len(arm_sim.URDF_JOINTS)
    assert [float(f) for f in fields][0] == pytest.approx(sim.angles['q1'], abs=1e-4)


def test_csv_is_stable_when_nothing_moves():
    """The GUI throttles renderer updates by comparing this string."""
    sim = arm_sim.ArmSim()
    sim.step(velocities(TW=1.0), 1.0)
    before = sim.angles_csv()
    sim.step(velocities(), 1.0)
    assert sim.angles_csv() == before


def test_describe_covers_every_wire_joint():
    sim = arm_sim.ArmSim()
    assert len(sim.describe()) == len(proto.JOINT_IDS)
