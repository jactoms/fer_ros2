"""Unit tests of the hand timeline: superposition, continuity, events (no ROS, no MuJoCo)."""
import json

from fer_hand_mjc.scenario.timeline import Timeline
from fer_hand_mjc.scenario.units import reach, Unit
import numpy as np
import pytest

REST = (0.45, 0.0, 0.30)
OLD = np.array([0.50, 0.15, 0.35])
NEW = np.array([0.50, -0.05, 0.35])


def _double_step(t_change=0.3):
    """Flash & Henis superposition: reach to OLD, then a second unit OLD -> NEW added on top."""
    tl = Timeline(REST)
    tl.add(reach(0.0, 0.8, REST, OLD))
    tl.add(reach(t_change, 0.6, OLD, NEW, label='target change'))
    return tl


def test_rest_before_and_sum_after():
    tl = _double_step()
    assert tl.position(-1.0) == pytest.approx(REST)
    assert tl.position(0.0) == pytest.approx(REST)
    assert tl.position(10.0) == pytest.approx(NEW)  # ends at the new target
    assert tl.end_time == pytest.approx(0.9)
    assert tl.physical


def test_superposition_is_the_sum_of_the_units():
    tl = _double_step()
    for t in np.linspace(0.0, 1.0, 11):
        expected = np.asarray(REST) + sum(u.state(t)[0] for u in tl.units)
        assert tl.position(t) == pytest.approx(expected)


def test_continuous_through_the_target_change():
    tl = _double_step(t_change=0.3)
    eps = 1e-7
    before, after = tl.sample(0.3 - eps), tl.sample(0.3 + eps)
    assert after.position == pytest.approx(before.position, abs=1e-6)
    assert after.velocity == pytest.approx(before.velocity, abs=1e-5)
    assert after.acceleration == pytest.approx(before.acceleration, abs=1e-3)


def test_sampled_derivatives_match_finite_differences():
    tl = _double_step()
    h = 1e-5
    for t in np.linspace(0.05, 0.85, 9):
        s, sp, sm = tl.sample(t), tl.sample(t + h), tl.sample(t - h)
        assert s.velocity == pytest.approx((sp.position - sm.position) / (2 * h), abs=1e-6)
        assert s.acceleration == pytest.approx((sp.velocity - sm.velocity) / (2 * h), abs=1e-5)


def test_independent_of_call_order_and_step_rate():
    tl = _double_step()
    ts = np.linspace(0.0, 1.0, 51)
    forward = [tl.position(t) for t in ts]
    backward = [tl.position(t) for t in ts[::-1]][::-1]
    assert np.allclose(forward, backward)
    assert tl.position(0.5) == pytest.approx(tl.position(0.5))


def test_jump_makes_the_timeline_non_physical():
    tl = Timeline(REST)
    tl.add(Unit(1.0, 0.0, (0.1, 0.0, 0.0), physical=False, label='jump'))
    assert not tl.physical
    assert tl.position(1.0)[0] == pytest.approx(REST[0] + 0.1)


def test_events_sorted_and_published_once():
    tl = _double_step()
    tl.add_event(0.3, 'perturbation', type='target_change', offset=[0.0, -0.2, 0.0])
    tl.add_event(0.0, 'phase', name='reach')
    tl.add_event(0.9, 'phase', name='present')
    assert [e.t for e in tl.events] == [0.0, 0.3, 0.9]
    published = []
    for t0, t1 in zip(np.arange(-0.01, 1.0, 0.01), np.arange(0.0, 1.01, 0.01)):
        published += tl.events_between(t0, t1)
    assert [e.t for e in published] == [0.0, 0.3, 0.9]  # each exactly once
    msg = json.loads(tl.events[1].to_json(stamp=12.5))
    assert msg == {'t': 0.3, 'kind': 'perturbation', 'type': 'target_change',
                   'offset': [0.0, -0.2, 0.0], 'stamp': 12.5}


def test_invalid_rest_rejected():
    with pytest.raises(ValueError):
        Timeline((0.4, 0.0))
