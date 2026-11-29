"""Tests of the scenario files, the loader and the replay source (no ROS, no MuJoCo)."""
import copy
import json

from fer_hand_mjc.scenario.loader import (
    check, load, load_regions, resolve, Resolved, scenario_dir)
from fer_hand_mjc.scenario.replay import read_replay, Replay, write_replay
import numpy as np
import pytest

SHIPPED = sorted(p.stem for p in scenario_dir().glob('[NPS]*.yaml'))
SEEDS = range(25)


def test_shipped_scenarios_exist():
    assert {'N1_reach_present', 'N2_present_drift', 'N3_speed_levels', 'P1_target_change',
            'S1_jump'} <= set(SHIPPED)
    assert 'default' in load_regions()


@pytest.mark.parametrize('name', SHIPPED)
def test_every_seed_resolves_inside_the_region(name):
    regions = load_regions()
    spec = load(name)
    for seed in SEEDS:
        r = resolve(spec, seed, regions)
        source = r.source()
        assert r.attempt < 50
        assert region_ok(regions[r.region], r, source)
        assert source.physical == (spec['class'] != 'S')  # N and P are human-like
        kinds = [e['kind'] for e in r.events]
        assert kinds[0] == 'phase' and kinds[-1] == 'end'
        assert [e['t'] for e in r.events] == sorted(e['t'] for e in r.events)
        assert source.position(-1.0) == pytest.approx(r.rest)  # at rest before the start
        end = source.end_time
        assert np.linalg.norm(source.sample(end + 1.0).velocity) == 0.0  # at rest after it


def region_ok(region, resolved, source):
    return region.violations(source, resolved.present,
                             physical=source.physical) == []


@pytest.mark.parametrize('name', SHIPPED)
def test_same_seed_same_scenario_and_json_round_trip(name):
    a, b = resolve(name, 11), resolve(name, 11)
    assert a.to_json() == b.to_json()
    assert resolve(name, 12).to_json() != a.to_json()
    back = Resolved.from_dict(json.loads(a.to_json()))
    sa, sb = a.source(), back.source()
    for t in np.linspace(-0.5, sa.end_time + 0.5, 50):
        assert sb.position(t) == pytest.approx(sa.position(t))


def test_speed_levels_cover_slow_medium_fast():
    durations = {resolve('N3_speed_levels', s).sampled['phases[1].reach.duration']
                 for s in range(30)}
    assert durations == {1.4, 0.9, 0.5}


def test_target_change_lands_where_the_event_says():
    r = resolve('P1_target_change', 4)
    change = next(e for e in r.events if e['kind'] == 'perturbation')
    assert change['data']['type'] == 'target_change'
    present = next(e for e in r.events if e['data'].get('name') == 'present')
    assert r.source().position(present['t'] + 0.5) == pytest.approx(change['data']['target'])
    reach = next(e for e in r.events if e['data'].get('name') == 'reach')
    assert 0.01 <= change['t'] - reach['t'] <= 0.30  # double-step timing


def test_jump_is_10_cm():
    r = resolve('S1_jump', 0)
    jump = next(e for e in r.events if e['kind'] == 'perturbation')
    s = r.source()
    step = s.position(jump['t']) - s.position(jump['t'] - 1e-6)
    assert np.linalg.norm(step) == pytest.approx(0.10)
    assert step[2] == pytest.approx(0.0)


def _minimal():
    return {'name': 'x', 'class': 'N', 'purpose': 'test',
            'phases': [{'reach': {'duration': 1.0}}, {'present': {'duration': 1.0}}]}


@pytest.mark.parametrize('mutate', [
    lambda s: s.pop('purpose'),
    lambda s: s.update({'class': 'Q'}),
    lambda s: s.update({'colour': 'red'}),
    lambda s: s['phases'].append({'dance': {}}),
    lambda s: s['phases'][0]['reach'].update({'speed': 1.0}),
    lambda s: s['phases'].append({'jump': {'offset': [0.0, 0.1, 0.0]}}),  # jump in class N
    lambda s: s.update({'replay': {'file': 'x.csv'}}),                    # phases and replay
])
def test_malformed_specs_rejected(mutate):
    spec = _minimal()
    check(copy.deepcopy(spec))
    mutate(spec)
    with pytest.raises(ValueError):
        check(spec)


def test_minimal_spec_resolves_and_change_needs_a_reach():
    # reach 1 s + present 1 s without drift: the length counts the present phase too
    assert resolve(_minimal(), 0).source().end_time == pytest.approx(2.0)
    spec = _minimal()
    spec['phases'].insert(0, {'change': {'after_reach_start': 0.1, 'offset': [0, 0.1, 0],
                                         'duration': 0.5}})
    with pytest.raises(ValueError):
        resolve(spec, 0)


def test_unknown_scenario_name():
    with pytest.raises(FileNotFoundError):
        load('no_such_scenario')


# --- replay ---------------------------------------------------------------------------------

def _write_reach(path, n=121):
    t = np.linspace(0.0, 1.0, n)
    tau = t
    s = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
    p = np.outer(1 - s, [0.8, 0.0, 0.15]) + np.outer(s, [0.45, 0.0, 0.31])
    write_replay(path, t, p, source='synthetic minimum-jerk reach', rate_hz=120)
    return t, p


def test_replay_round_trip_and_sampling(tmp_path):
    path = tmp_path / 'reach.csv'
    t, p = _write_reach(path)
    header, rt, rp = read_replay(path)
    assert header['frame'] == 'world' and header['rate_hz'] == '120'
    assert rp == pytest.approx(p, abs=1e-6)
    r = Replay(path)
    assert r.end_time == pytest.approx(1.0)
    assert r.position(0.5) == pytest.approx([0.625, 0.0, 0.23], abs=1e-4)
    assert np.linalg.norm(r.sample(0.5).velocity) == pytest.approx(1.875 * 0.385, rel=0.01)
    assert r.position(5.0) == pytest.approx(p[-1], abs=1e-6)  # holds the last sample


def test_replay_time_scaling_and_offset(tmp_path):
    path = tmp_path / 'reach.csv'
    _write_reach(path)
    normal, fast = Replay(path), Replay(path, speed=2.0, offset=(0.0, 0.1, 0.0))
    assert fast.end_time == pytest.approx(0.5)
    assert fast.position(0.25) == pytest.approx(normal.position(0.5) + [0.0, 0.1, 0.0])
    assert fast.sample(0.25).velocity == pytest.approx(2.0 * normal.sample(0.5).velocity)


def test_replay_scenario_resolves(tmp_path):
    _write_reach(tmp_path / 'reach.csv')
    spec = {'name': 'R', 'class': 'N', 'purpose': 'replay test',
            'replay': {'file': 'reach.csv', 'speed': 1.5},
            '_path': str(tmp_path / 'R.yaml')}
    r = resolve(spec, 0)
    assert r.replay['speed'] == 1.5
    assert r.source().end_time == pytest.approx(1.0 / 1.5)


@pytest.mark.parametrize('text', [
    'no header\nt,x,y,z\n0,0,0,0\n1,1,1,1\n',
    '# fer_hand_replay v1\n# units: m, s\nt,x,y,z\n0,0,0,0\n1,1,1,1\n',            # no frame
    '# fer_hand_replay v1\n# frame: w\n# units: mm, s\nt,x,y,z\n0,0,0,0\n1,1,1,1\n',
    '# fer_hand_replay v1\n# frame: w\n# units: m, s\nt,x,y\n0,0,0\n1,1,1\n',
    '# fer_hand_replay v1\n# frame: w\n# units: m, s\nt,x,y,z\n0,0,0,0\n0,1,1,1\n',  # t equal
])
def test_bad_replay_files_rejected(tmp_path, text):
    path = tmp_path / 'bad.csv'
    path.write_text(text)
    with pytest.raises(ValueError):
        read_replay(path)
