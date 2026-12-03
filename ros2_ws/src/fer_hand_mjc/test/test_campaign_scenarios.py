"""Every shipped scenario (package N/P/S and the campaign scenarios C, E, H, L, R, W) resolves."""
from fer_hand_mjc.scenario.loader import resolve, scenario_dir
import pytest

ALL = sorted(p.stem for p in scenario_dir().glob('*.yaml') if p.stem != 'regions')


def test_campaign_scenarios_are_shipped():
    for name in ('C1_cross_lr', 'C9_side_then_curve', 'E1_stop_early', 'H1_high',
                 'R7_lateral_reach', 'W2_pull_back'):
        assert name in ALL


@pytest.mark.parametrize('name', ALL)
def test_resolves(name):
    r = resolve(name, 0)
    assert r.name == name and r.source().end_time > 0.0
