"""Unit tests of the hand's orientation: rotation maths, turning units, scenarios, replay."""
import math

from fer_hand_mjc.motions import HandMotion
from fer_hand_mjc.scenario.loader import resolve
from fer_hand_mjc.scenario.replay import Replay, write_replay
from fer_hand_mjc.scenario.rotation import (angle_between, matrix_from_quat, quat_conjugate,
                                            quat_from_rotvec, quat_multiply, rotvec_from_quat,
                                            skew, slerp)
from fer_hand_mjc.scenario.timeline import Timeline
from fer_hand_mjc.scenario.units import Unit
import numpy as np
import pytest

REST = (0.80, 0.0, 0.15)
IDENTITY = np.array([0.0, 0.0, 0.0, 1.0])


def _numeric_angular_velocity(source, t, h=1e-5):
    """World-frame angular velocity from orientations at t -+ h."""
    q_minus, q_plus = source.sample(t - h).orientation, source.sample(t + h).orientation
    return rotvec_from_quat(quat_multiply(q_plus, quat_conjugate(q_minus))) / (2 * h)


def test_rotation_vector_and_quaternion_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(50):
        phi = rng.uniform(-1.0, 1.0, 3) * rng.uniform(0.0, 3.0)
        if np.linalg.norm(phi) >= math.pi:
            continue
        assert rotvec_from_quat(quat_from_rotvec(phi)) == pytest.approx(phi, abs=1e-12)
    assert rotvec_from_quat(quat_from_rotvec([1e-10, 0.0, 0.0])) == pytest.approx(
        [1e-10, 0.0, 0.0], abs=1e-15)


def test_matrix_of_a_quarter_turn_about_z():
    m = matrix_from_quat(quat_from_rotvec([0.0, 0.0, math.pi / 2]))
    assert m @ np.array([1.0, 0.0, 0.0]) == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)


def test_skew_is_the_cross_product():
    assert skew([1.0, 2.0, 3.0]) @ np.array([4.0, 5.0, 6.0]) == pytest.approx(
        np.cross([1.0, 2.0, 3.0], [4.0, 5.0, 6.0]))


def test_slerp_takes_the_short_way_and_hits_the_ends():
    a = quat_from_rotvec([0.0, 0.0, 0.2])
    b = -quat_from_rotvec([0.0, 0.0, 0.8])  # same rotation, other hemisphere
    assert angle_between(slerp(a, b, 0.0), a) == pytest.approx(0.0, abs=1e-12)
    assert angle_between(slerp(a, b, 1.0), b) == pytest.approx(0.0, abs=1e-12)
    assert angle_between(slerp(a, b, 0.5), quat_from_rotvec([0.0, 0.0, 0.5])) == pytest.approx(
        0.0, abs=1e-12)


def test_turning_unit_is_smooth_and_ends_turned():
    tl = Timeline(REST)
    tl.add(Unit(0.0, 0.8, np.zeros(3), rotation=[0.0, 0.0, 0.6], label='turn'))
    assert tl.sample(-0.1).orientation == pytest.approx(IDENTITY)
    assert angle_between(tl.sample(5.0).orientation, quat_from_rotvec([0.0, 0.0, 0.6])) == \
        pytest.approx(0.0, abs=1e-12)
    assert tl.sample(0.0).angular_velocity == pytest.approx(np.zeros(3))
    assert tl.sample(0.8).angular_velocity == pytest.approx(np.zeros(3))
    peak = max(np.linalg.norm(tl.sample(t).angular_velocity) for t in np.linspace(0, 0.8, 81))
    assert peak == pytest.approx(1.875 * 0.6 / 0.8, rel=1e-3)  # minimum-jerk peak rate
    assert tl.position(0.4) == pytest.approx(REST)  # a turn alone does not move the hand


def test_angular_velocity_matches_finite_differences_for_overlapping_turns():
    # Two overlapping turns about different axes: the second turns the hand as the first left
    # it, and the published angular velocity is that of the composed orientation.
    tl = Timeline(REST)
    tl.add(Unit(0.0, 1.0, [0.3, 0.0, 0.0], rotation=[0.9, 0.0, 0.0]))
    tl.add(Unit(0.4, 0.8, np.zeros(3), rotation=[0.0, 0.7, 0.4]))
    for t in np.linspace(0.05, 1.15, 12):
        assert tl.sample(t).angular_velocity == pytest.approx(
            _numeric_angular_velocity(tl, t), abs=1e-6)
    expected = quat_multiply(quat_from_rotvec([0.0, 0.7, 0.4]), quat_from_rotvec([0.9, 0.0, 0.0]))
    assert angle_between(tl.sample(2.0).orientation, expected) == pytest.approx(0.0, abs=1e-12)


def test_consecutive_turns_about_different_axes_are_each_exact():
    # 30 deg about z, then 30 deg about x: each step is exactly 30 deg (a sum of rotation vectors
    # would make the second one 29.5 deg).
    tl = Timeline(REST)
    tl.add(Unit(1.0, 0.0, np.zeros(3), physical=False, rotation=[0.0, 0.0, 0.52]))
    tl.add(Unit(2.0, 0.0, np.zeros(3), physical=False, rotation=[0.52, 0.0, 0.0]))
    q1, q2 = tl.sample(1.5).orientation, tl.sample(2.5).orientation
    assert angle_between(q1, q2) == pytest.approx(0.52, abs=1e-12)
    assert rotvec_from_quat(quat_multiply(q2, quat_conjugate(q1))) == pytest.approx(
        [0.52, 0.0, 0.0], abs=1e-12)  # about the world x axis


def test_turn_jump_is_a_step_of_the_orientation_only():
    tl = Timeline(REST)
    tl.add(Unit(1.0, 0.0, np.zeros(3), physical=False, rotation=[0.0, 0.0, 0.52]))
    assert tl.sample(0.99).orientation == pytest.approx(IDENTITY)
    assert angle_between(tl.sample(1.0).orientation, IDENTITY) == pytest.approx(0.52)
    assert tl.position(1.0) == pytest.approx(REST)
    assert not tl.physical


def test_unit_rejects_a_bad_rotation():
    with pytest.raises(ValueError):
        Unit(0.0, 1.0, np.zeros(3), rotation=[0.0, 1.0])
    with pytest.raises(ValueError):
        Unit(0.0, 1.0, np.zeros(3), rotation=[0.0, math.nan, 0.0])


@pytest.mark.parametrize('seed', range(6))
def test_n4_turns_while_presenting_and_turns_back_on_withdraw(seed):
    r = resolve('N4_present_turn', seed)
    src = r.source()
    events = {e['data'].get('name'): e['t'] for e in r.events if e['kind'] == 'phase'}
    turn = next(e for e in r.events if e['data'].get('name') == 'turn')
    # The deliberate turn is about x, 0.5 or 0.8 rad.
    assert abs(turn['data']['rotation'][0]) in (0.5, 0.8)
    before = src.sample(turn['t']).orientation
    after = src.sample(turn['t'] + turn['data']['duration']).orientation
    assert angle_between(before, after) > 0.3  # turned (plus a little drift)
    assert angle_between(src.sample(src.end_time + 0.1).orientation, IDENTITY) == \
        pytest.approx(0.0, abs=1e-9)
    assert events['withdraw'] > events['present']
    for t in np.linspace(0.0, src.end_time, 60):
        assert src.sample(t).angular_velocity == pytest.approx(
            _numeric_angular_velocity(src, t), abs=1e-5)
    assert src.physical


@pytest.mark.parametrize('seed', range(4))
def test_s2_steps_the_orientation_by_30_degrees_twice(seed):
    r = resolve('S2_turn_jump', seed)
    src = r.source()
    jumps = [e for e in r.events if e['data'].get('type') == 'jump']
    assert len(jumps) == 2
    for jump in jumps:
        assert jump['data']['offset'] == [0.0, 0.0, 0.0]
        assert np.linalg.norm(jump['data']['turn']) == pytest.approx(0.52)
        q0, q1 = src.sample(jump['t'] - 1e-6).orientation, src.sample(jump['t']).orientation
        assert angle_between(q0, q1) == pytest.approx(0.52, abs=1e-6)
        assert src.sample(jump['t']).position == pytest.approx(
            src.sample(jump['t'] - 1e-6).position, abs=1e-6)
    assert not src.physical


def test_turn_drift_stays_within_its_radius():
    at = [0.45, 0.0, 0.30]  # presenting inside the Follow workspace
    spec = {'name': 'drift', 'class': 'N', 'purpose': 'test', 'rest': at,
            'phases': [{'present': {'duration': 20.0, 'turn_drift_speed': 0.1}}]}
    src = resolve(spec, 3).source()
    angles = [np.linalg.norm(src.rotation_vector(t)) for t in np.linspace(0.0, 20.0, 201)]
    assert max(angles) > 0.05  # it does drift
    assert max(angles) <= 0.15 * math.sqrt(3) * 1.05  # about inside the +-0.15 rad box
    assert src.position(10.0) == pytest.approx(at)  # only the orientation drifts


def test_jump_needs_an_offset_or_a_turn():
    spec = {'name': 'bad', 'class': 'S', 'purpose': 'test', 'rest': list(REST),
            'phases': [{'jump': {}}]}
    with pytest.raises(ValueError, match='offset or turn'):
        resolve(spec, 0)


def test_resolved_units_without_rotation_still_load():
    # A resolved scenario stored before the orientation existed has no 'rotation' per unit.
    r = resolve('N1_reach_present', 2)
    d = r.to_dict()
    for u in d['units']:
        del u['rotation']
    old = type(r).from_dict(d).source()
    assert old.position(1.0) == pytest.approx(r.source().position(1.0))
    assert old.sample(1.0).orientation == pytest.approx(IDENTITY)


def test_replay_with_orientation(tmp_path):
    t = np.linspace(0.0, 1.0, 121)
    p = np.column_stack([0.8 - 0.3 * t, np.zeros_like(t), 0.15 + 0.1 * t])
    q = np.array([quat_from_rotvec([0.0, 0.0, 0.9 * ti]) for ti in t])
    q[::2] *= -1.0  # sign flips between samples (as from a tracker) must not matter
    path = tmp_path / 'turn.csv'
    write_replay(path, t, p, source='test', orientations=q)
    replay = Replay(path, speed=2.0)
    assert angle_between(replay.sample(0.25).orientation,
                         quat_from_rotvec([0.0, 0.0, 0.45])) == pytest.approx(0.0, abs=1e-6)
    assert replay.sample(0.25).angular_velocity == pytest.approx([0.0, 0.0, 1.8], abs=1e-3)
    assert replay.sample(5.0).angular_velocity == pytest.approx(np.zeros(3))
    assert angle_between(replay.sample(5.0).orientation,
                         quat_from_rotvec([0.0, 0.0, 0.9])) == pytest.approx(0.0, abs=1e-6)


def test_replay_without_orientation_keeps_the_rest_orientation(tmp_path):
    t = np.linspace(0.0, 1.0, 11)
    path = tmp_path / 'still.csv'
    write_replay(path, t, np.tile(REST, (len(t), 1)))
    assert Replay(path).sample(0.5).orientation == pytest.approx(IDENTITY)


def test_sine_motion_turns_in_phase_with_its_position():
    motion = HandMotion('sine', sine_frequency=0.25, sine_rotation_amplitude=(0.5, 0.0, 0.0))
    assert motion.orientation(0.0) == pytest.approx(IDENTITY)
    assert angle_between(motion.orientation(1.0), quat_from_rotvec([0.5, 0.0, 0.0])) == \
        pytest.approx(0.0, abs=1e-12)  # a quarter period: the full amplitude
    assert HandMotion('static').orientation(3.0) == pytest.approx(IDENTITY)
    assert HandMotion('sine').orientation(1.0) == pytest.approx(IDENTITY)  # default: no turn
