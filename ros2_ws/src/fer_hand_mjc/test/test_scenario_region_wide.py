"""Wide workspace region (3 Dec option): larger Follow box cut by a reach limit."""
from fer_hand_mjc.scenario.loader import load_regions
from fer_hand_mjc.scenario.region import Region
import numpy as np
import pytest


def test_wide_region_has_a_reach_limit_and_the_default_none():
    regions = load_regions()
    assert regions['default'].follow_reach is None
    center, radius = regions['wide'].follow_reach
    assert np.allclose(center, [0.0, 0.0, 0.123]) and radius == pytest.approx(0.77)


@pytest.mark.parametrize('goal, inside', [
    ([0.65, 0.35, 0.25], True),    # far and low: reachable with the gripper down
    ([0.40, 0.30, 0.60], True),    # near and high
    ([0.65, 0.35, 0.60], False),   # far and high: beyond reach (inside the box)
    ([0.70, 0.00, 0.50], False),
    ([0.25, 0.00, 0.40], False),   # outside the box
])
def test_wide_follow_workspace(goal, inside):
    assert load_regions()['wide'].follow_contains(goal) is inside


def test_default_follow_workspace_is_the_box():
    default = load_regions()['default']
    assert default.follow_contains([0.60, 0.30, 0.50])
    assert not default.follow_contains([0.62, 0.0, 0.40])


def test_invalid_reach_rejected():
    spec = {'transfer': {'min': [0.4, -0.1, 0.3], 'max': [0.5, 0.1, 0.3]},
            'rest': {'min': [0.8, 0.0, 0.1], 'max': [0.8, 0.0, 0.1]},
            'follow_box': {'min': [0.3, -0.3, 0.2], 'max': [0.6, 0.3, 0.5]},
            'gripper_offset': [0.0, 0.0, 0.1], 'keepout_radius': 0.3, 'z_min': 0.05,
            'max_speed': 2.0, 'follow_reach': {'center': [0.0, 0.0], 'radius': 0.7}}
    with pytest.raises(ValueError):
        Region.from_spec('bad', spec)
    spec['follow_reach'] = {'center': [0.0, 0.0, 0.1], 'radius': 0.0}
    with pytest.raises(ValueError):
        Region.from_spec('bad', spec)
