"""Tests of sampling, region and the building blocks (no ROS, no MuJoCo)."""
import math

from fer_hand_mjc.scenario import blocks
from fer_hand_mjc.scenario.region import Box, Region
from fer_hand_mjc.scenario.sampling import Sampler
from fer_hand_mjc.scenario.timeline import Timeline
import numpy as np
import pytest

REST = np.array([0.80, 0.0, 0.15])
TARGET = np.array([0.45, 0.05, 0.31])
REGION_SPEC = {
    'transfer': {'min': [0.38, -0.15, 0.28], 'max': [0.52, 0.15, 0.34]},
    'rest': {'min': [0.78, -0.10, 0.12], 'max': [0.85, 0.10, 0.18]},
    'follow_box': {'min': [0.25, -0.30, 0.25], 'max': [0.60, 0.30, 0.50]},
    'gripper_offset': [0.0, 0.0, 0.1], 'keepout_radius': 0.3, 'z_min': 0.05,
    'max_speed': 2.0,
}


def _speed(tl, t0, t1, n=2001):
    ts = np.linspace(t0, t1, n)
    return ts, np.array([np.linalg.norm(tl.sample(t).velocity) for t in ts])


# --- sampling -------------------------------------------------------------------------------

def test_scalar_specs_and_record():
    s = Sampler(np.random.default_rng(1))
    assert s.scalar(0.3, 'a') == 0.3
    for _ in range(200):
        assert 0.2 <= s.scalar({'uniform': [0.2, 0.4]}, 'b') <= 0.4
        assert s.scalar({'choice': [1.4, 0.9, 0.5]}, 'c') in (1.4, 0.9, 0.5)
        assert 0.0 <= s.scalar({'normal': [0.1, 0.5], 'min': 0.0, 'max': 0.2}, 'd') <= 0.2
    assert set(s.record) == {'a', 'b', 'c', 'd'}


def test_vector_specs():
    region = Region.from_spec('default', REGION_SPEC)
    s = Sampler(np.random.default_rng(2), region.boxes())
    for _ in range(100):
        assert region.transfer.contains(s.vector({'region': 'transfer'}, 'to'))
        v = s.vector({'norm': {'uniform': [0.05, 0.2]}, 'plane': 'xy'}, 'off')
        assert v[2] == 0.0 and 0.05 <= np.linalg.norm(v) <= 0.2
    assert s.vector([0.1, {'uniform': [0.0, 1.0]}, 0.3], 'p')[0] == 0.1
    box = s.vector({'uniform_box': {'min': [0, 0, 0], 'max': [1, 1, 1]}}, 'q')
    assert np.all((0 <= box) & (box <= 1))


def test_same_seed_same_draws():
    a = Sampler(np.random.default_rng(7))
    b = Sampler(np.random.default_rng(7))
    assert [a.scalar({'uniform': [0, 1]}, str(i)) for i in range(10)] == \
        [b.scalar({'uniform': [0, 1]}, str(i)) for i in range(10)]


@pytest.mark.parametrize('spec', [True, 'x', {'uniform': [1.0, 0.0]}, {'uniform': [0.0]},
                                  {'choice': []}, {'gauss': [0, 1]},
                                  {'normal': [0, 1], 'min': 2.0, 'max': 1.0}])
def test_invalid_scalar_specs(spec):
    with pytest.raises(ValueError):
        Sampler(np.random.default_rng(0)).scalar(spec, 'x')


@pytest.mark.parametrize('spec', [[0.1, 0.2], {'region': 'nowhere'},
                                  {'norm': 0.1, 'plane': 'yz'}, 'x'])
def test_invalid_vector_specs(spec):
    with pytest.raises(ValueError):
        Sampler(np.random.default_rng(0)).vector(spec, 'x')


# --- region ---------------------------------------------------------------------------------

def test_region_violations():
    region = Region.from_spec('default', REGION_SPEC)
    tl = Timeline(REST)
    blocks.add_reach(tl, 0.0, REST, TARGET, 1.0)
    assert region.violations(tl, [(1.0, 1.5)], physical=True) == []
    into_base = Timeline(REST)
    blocks.add_reach(into_base, 0.0, REST, (0.1, 0.0, 0.3), 1.0)
    assert any('keepout' in m for m in region.violations(into_base, [], physical=True))
    too_fast = Timeline(REST)
    blocks.add_reach(too_fast, 0.0, REST, TARGET, 0.2)
    assert any('faster' in m for m in region.violations(too_fast, [], physical=True))
    assert region.violations(too_fast, [], physical=False) == []
    outside = Timeline(REST)  # presenting with the gripper above the follow box
    blocks.add_reach(outside, 0.0, REST, (0.45, 0.0, 0.45), 1.0)
    assert any('follow_box' in m for m in region.violations(outside, [(1.0, 2.0)], True))


# --- blocks ---------------------------------------------------------------------------------

def test_reach_peaks_at_peak_at_and_ends_at_target():
    tl = Timeline(REST)
    blocks.add_reach(tl, 0.5, REST, TARGET, 1.0, peak_at=0.42)
    ts, v = _speed(tl, 0.5, 1.5)
    assert (ts[v.argmax()] - 0.5) == pytest.approx(0.42, abs=1e-3)
    assert tl.position(2.0) == pytest.approx(TARGET)


def test_scatter_is_corrected_with_overlapping_sub_movement():
    rng = np.random.default_rng(3)
    error = blocks.scatter_error(rng, 0.01, np.linalg.norm(TARGET - REST), 1.0)
    tl = Timeline(REST)
    blocks.add_reach(tl, 0.0, REST, TARGET, 1.0, error=error)
    assert len(tl.units) == 2
    corr = tl.units[1]
    assert corr.label == 'correction'
    assert corr.start == pytest.approx(1.0 - blocks.CORRECTION_LEAD)  # overlaps the main reach
    assert tl.position(5.0) == pytest.approx(TARGET)  # settles on the intended target
    no_corr = Timeline(REST)
    blocks.add_reach(no_corr, 0.0, REST, TARGET, 1.0, error=error, correct=False)
    assert no_corr.position(5.0) == pytest.approx(TARGET + error)


def test_scatter_grows_with_speed():
    rng = np.random.default_rng(4)
    slow = np.std([blocks.scatter_error(rng, 0.01, 0.4, 1.4) for _ in range(4000)], axis=0)
    fast = np.std([blocks.scatter_error(rng, 0.01, 0.4, 0.5) for _ in range(4000)], axis=0)
    assert np.mean(fast) / np.mean(slow) == pytest.approx(1.4 / 0.5, rel=0.1)
    assert blocks.scatter_error(rng, 0.0, 0.4, 1.0) == pytest.approx(np.zeros(3))


def test_target_change_is_smooth_and_ends_at_the_new_target():
    tl = Timeline(REST)
    blocks.add_reach(tl, 0.0, REST, TARGET, 1.0)
    new = TARGET + np.array([0.0, -0.15, 0.0])
    blocks.add_target_change(tl, 0.2, TARGET, new, 0.6)
    assert tl.position(3.0) == pytest.approx(new)
    eps = 1e-7
    a, b = tl.sample(0.2 - eps), tl.sample(0.2 + eps)
    assert b.velocity == pytest.approx(a.velocity, abs=1e-5)
    assert b.acceleration == pytest.approx(a.acceleration, abs=1e-3)


def test_drift_speed_and_bounds():
    rng = np.random.default_rng(5)
    box = Box(TARGET - 0.05, TARGET + 0.05)
    tl = Timeline(TARGET)
    net = blocks.add_drift(tl, rng, 0.0, 20.0, 0.02, TARGET, box)
    assert tl.end_time <= 20.0 + 1e-9
    assert all(u.label == 'drift' and u.duration <= 2.0 + 1e-9 for u in tl.units)
    assert all(u.duration >= 1.0 - 1e-9 for u in tl.units if u.end < 20.0 - 1e-9)
    assert tl.position(25.0) == pytest.approx(TARGET + net)
    ts, v = _speed(tl, 0.0, 20.0, 4001)
    path_speed = float(np.mean(v))  # uniform grid: mean speed along the path
    assert 0.5 * 0.02 <= path_speed <= 2.5 * 0.02  # unit average speed 2 cm/s, overlapping
    assert all(box.contains(tl.position(t), tol=0.02) for t in ts)
    assert np.all(np.abs([tl.sample(t).jerk for t in ts]) < 10.0)  # slow and smooth


def test_no_drift_at_zero_speed():
    tl = Timeline(TARGET)
    net = blocks.add_drift(tl, np.random.default_rng(0), 0.0, 5.0, 0.0, TARGET,
                           Box(TARGET - 0.05, TARGET + 0.05))
    assert net == pytest.approx(np.zeros(3)) and tl.units == ()


def test_jump_is_non_physical():
    tl = Timeline(TARGET)
    blocks.add_jump(tl, 2.0, (0.0, 0.1, 0.0))
    assert not tl.physical
    assert tl.position(2.0)[1] == pytest.approx(TARGET[1] + 0.1)
    assert math.isclose(tl.position(1.999)[1], TARGET[1])
