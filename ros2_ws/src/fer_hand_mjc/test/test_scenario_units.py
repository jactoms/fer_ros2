"""Unit tests of the minimum-jerk units (no ROS, no MuJoCo)."""
import math

from fer_hand_mjc.scenario.units import (
    bump, MAX_WARP, min_jerk, peak_position, reach, Unit, warp_for_peak, warped_min_jerk)
import numpy as np
import pytest

D = np.array([0.3, -0.1, 0.05])
T = 0.8


def _speed_samples(unit, n=4001):
    ts = np.linspace(unit.start, unit.end, n)
    return ts, np.array([np.linalg.norm(unit.state(t)[1]) for t in ts])


def test_min_jerk_shape_rest_to_rest():
    assert min_jerk(0.0) == pytest.approx((0.0, 0.0, 0.0, 60.0))
    assert min_jerk(1.0) == pytest.approx((1.0, 0.0, 0.0, 60.0))  # jerk bounded, not zero
    assert min_jerk(0.5)[0] == pytest.approx(0.5)


def test_unit_starts_and_ends_at_rest_and_holds():
    u = Unit(1.0, T, D)
    for t in (0.0, 1.0):
        p, v, a, _ = u.state(t)
        assert p == pytest.approx(np.zeros(3)) and v == pytest.approx(np.zeros(3))
        assert a == pytest.approx(np.zeros(3))
    for t in (1.0 + T, 5.0):
        p, v, a, _ = u.state(t)
        assert p == pytest.approx(D) and v == pytest.approx(np.zeros(3))
        assert a == pytest.approx(np.zeros(3))
    eps = 1e-6  # continuity just inside the ends
    assert u.state(1.0 + eps)[2] == pytest.approx(np.zeros(3), abs=1e-3)
    assert u.state(1.0 + T - eps)[2] == pytest.approx(np.zeros(3), abs=1e-3)


def test_peak_speed_and_acceleration_formulas():
    u = Unit(0.0, T, D)
    dist = np.linalg.norm(D)
    ts, speed = _speed_samples(u)
    assert speed.max() == pytest.approx(1.875 * dist / T, rel=1e-4)
    assert ts[speed.argmax()] == pytest.approx(T / 2, abs=T / 2000)
    t_acc = (3.0 - math.sqrt(3.0)) / 6.0 * T  # where the acceleration peaks
    assert np.linalg.norm(u.state(t_acc)[2]) == pytest.approx(
        10.0 / math.sqrt(3.0) * dist / T ** 2, rel=1e-9)  # 5.774 D / T^2


@pytest.mark.parametrize('profile,warp', [('minjerk', 0.0), ('minjerk', 0.6),
                                          ('minjerk', -0.8), ('bump', 0.0)])
def test_analytic_derivatives_match_finite_differences(profile, warp):
    u = Unit(0.2, T, D, profile=profile, warp=warp)
    h = 1e-5
    for t in np.linspace(0.25, 0.95, 9):
        p0, v0, a0, j0 = u.state(t)
        pp, vp, ap, _ = u.state(t + h)
        pm, vm, am, _ = u.state(t - h)
        assert v0 == pytest.approx((pp - pm) / (2 * h), abs=1e-6)
        assert a0 == pytest.approx((vp - vm) / (2 * h), abs=1e-5)
        assert j0 == pytest.approx((ap - am) / (2 * h), abs=1e-3)


@pytest.mark.parametrize('k', [0.3, 0.42, 0.5, 0.58, 0.7])
def test_warp_puts_the_speed_peak_at_k_and_stays_rest_to_rest(k):
    warp = warp_for_peak(k)
    assert peak_position(warp) == pytest.approx(k, abs=1e-6)
    u = Unit(0.0, T, D, warp=warp)
    ts, speed = _speed_samples(u)
    assert ts[speed.argmax()] / T == pytest.approx(k, abs=1e-3)
    assert u.state(T)[0] == pytest.approx(D)
    for tau in (0.0, 1.0):
        _, s1, s2, _ = warped_min_jerk(tau, warp)
        assert (s1, s2) == pytest.approx((0.0, 0.0), abs=1e-12)


def test_warp_range():
    assert peak_position(MAX_WARP) < 0.3 and peak_position(-MAX_WARP) > 0.7
    assert peak_position(0.0) == pytest.approx(0.5, abs=1e-6)  # golden section: ~1e-8
    with pytest.raises(ValueError):
        warp_for_peak(0.1)


def test_bump_goes_out_and_comes_back():
    assert bump(0.5)[0] == pytest.approx(1.0)
    for tau in (0.0, 1.0):
        assert bump(tau)[:3] == pytest.approx((0.0, 0.0, 0.0))
    u = Unit(0.0, T, D, profile='bump')
    assert u.state(T / 2)[0] == pytest.approx(D)
    assert u.state(T)[0] == pytest.approx(np.zeros(3))
    assert u.state(2 * T)[0] == pytest.approx(np.zeros(3))


def test_jump_is_a_flagged_step():
    u = Unit(1.0, 0.0, D, physical=False, label='jump')
    assert u.state(0.999)[0] == pytest.approx(np.zeros(3))
    assert u.state(1.0)[0] == pytest.approx(D)
    assert not u.physical


def test_reach_moves_between_two_points():
    u = reach(0.0, T, (0.4, 0.0, 0.3), (0.5, 0.2, 0.35))
    assert u.state(T)[0] == pytest.approx([0.1, 0.2, 0.05])
    assert u.label == 'reach'


@pytest.mark.parametrize('kwargs', [
    {'displacement': (0.1, 0.2)},
    {'profile': 'sine'},
    {'duration': -0.1},
    {'duration': 0.0},                       # a jump must be flagged non-physical
    {'duration': 0.0, 'physical': False, 'profile': 'bump'},
    {'physical': False},                     # non-physical only for jumps
    {'warp': 0.99},
    {'warp': 0.3, 'profile': 'bump'},
    {'start': math.nan},
])
def test_invalid_units_rejected(kwargs):
    args = {'start': 0.0, 'duration': T, 'displacement': D}
    args.update(kwargs)
    with pytest.raises(ValueError):
        Unit(**args)
