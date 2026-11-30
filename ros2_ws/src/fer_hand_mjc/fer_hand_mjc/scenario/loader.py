"""
Scenario files: load -> resolve (draw every value with the seed) -> motion source.

A scenario file (scenarios/*.yaml) has
  name, class (N | P | S), purpose, region (a name in regions.yaml, default 'default'),
  rest (vector spec, default {region: rest}),
and either `phases` (a list, each item one of the phases below) or `replay` (a recorded
trajectory, see replay.py: {file, speed, offset}).

Phases, in order of their items (times in s, positions in m, angles in rad, specs see
sampling.py; rotations are rotation vectors, axis * angle in the world frame, see rotation.py):
  wait:     {onset}                         hand at rest until onset has passed (B6)
  reach:    {to, duration, peak_at, scatter, correct, turn}
            minimum-jerk reach to `to` (default {region: transfer}); peak speed at fraction
            peak_at (B2, default 0.5); end-point error sd = scatter * peak speed (B5), corrected
            if correct (B4, default true); the hand turns by `turn` during it (default none)
  change:   {after_reach_start, offset, duration}
            target change: a second unit (B3) starting after_reach_start after the last reach
  present:  {duration, drift_speed, drift_unit_duration, turn_drift_speed}
            hand presents; drift (B7) within DRIFT_RADIUS of the presentation point, and drift
            of the orientation at turn_drift_speed (rad/s) within about TURN_DRIFT_RADIUS of
            the presented orientation (a box on the sum of the drift turns)
  turn:     {rotation, duration, peak_at}   minimum-jerk turn, the position kept
  jump:     {offset, turn}                  instant step of the position and/or the orientation
                                            (class S only)
  withdraw: {to, duration}                  reach back (default {region: rest}), turning back
                                            to the rest orientation, at a peak turning speed of
                                            at most WITHDRAW_TURN_SPEED (the turn then takes
                                            longer than the reach)
The hand starts at the rest orientation (the world frame's). It stands for the forearm in its
neutral (mid) rotation, so turns about x are pronation/supination from neutral, where the
functional range is about +-50 deg (Morrey et al. 1981); the block's flat side up is a visual
convention, not a palm facing up. Turns about z are the whole hand turning about the vertical
(during a reach mostly from the shoulder and elbow), not wrist deviation. Scenarios without a
turn draw the same values with the same seed as before the orientation existed.

resolve() repeats the draw (attempt 0, 1, ...) until the motion passes the region check, and
returns a Resolved: only concrete numbers, rebuildable without the sampler, published and stored
with every run.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Tuple, Union

from fer_hand_mjc.scenario import blocks
from fer_hand_mjc.scenario.region import Box, Region
from fer_hand_mjc.scenario.replay import Replay
from fer_hand_mjc.scenario.sampling import Sampler
from fer_hand_mjc.scenario.timeline import Timeline
from fer_hand_mjc.scenario.units import Unit
import numpy as np
import yaml

CLASSES = ('N', 'P', 'S')
MAX_ATTEMPTS = 200
# Peak speed of the withdraw's turn back to the rest orientation, rad/s: everyday forearm rotation
# peaks at about 3.2 rad/s (arXiv 2408.14361, abstract); 2.5 keeps the turn back at an ordinary
# pace. Undoing a large turn within a fast withdraw reached 4.3 rad/s before (literature check
# 30 Nov).
WITHDRAW_TURN_SPEED = 2.5
DRIFT_RADIUS = 0.05  # m; engineering choice: drift stays near the presentation point
# rad (~9 deg); engineering choice: orientation drift stays near the presented orientation
TURN_DRIFT_RADIUS = 0.15
TOP_KEYS = {'name', 'class', 'purpose', 'region', 'rest', 'phases', 'replay'}
PHASE_KEYS = {
    'wait': {'onset'},
    'reach': {'to', 'duration', 'peak_at', 'scatter', 'correct', 'turn'},
    'change': {'after_reach_start', 'offset', 'duration'},
    'present': {'duration', 'drift_speed', 'drift_unit_duration', 'turn_drift_speed'},
    'turn': {'rotation', 'duration', 'peak_at'},
    'jump': {'offset', 'turn'},
    'withdraw': {'to', 'duration'},
}


def scenario_dir() -> Path:
    """Directory of the shipped scenario files (installed share, else the source tree)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('fer_hand_mjc')) / 'scenarios'
        if installed.is_dir():
            return installed
    except Exception:  # not installed, or no ROS: use the source tree
        pass
    return Path(__file__).resolve().parents[2] / 'scenarios'


def find_scenario(name: Union[str, Path]) -> Path:
    """Find a scenario: a path, or a shipped name with or without .yaml (N1_reach_present)."""
    path = Path(name)
    if path.is_file():
        return path
    for candidate in (scenario_dir() / path, scenario_dir() / f'{path}.yaml'):
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"scenario '{name}' not found (also not in {scenario_dir()})")


def load_regions(path: Optional[Union[str, Path]] = None) -> Dict[str, Region]:
    """All regions of regions.yaml (default: the shipped one)."""
    path = Path(path) if path else scenario_dir() / 'regions.yaml'
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    return {name: Region.from_spec(name, spec) for name, spec in data.items()}


def load(path: Union[str, Path]) -> Dict[str, Any]:
    """Read and check a scenario file; keeps its own path for relative replay files."""
    path = find_scenario(path)
    with open(path, 'r') as f:
        spec = yaml.safe_load(f)
    check(spec, str(path))
    spec['_path'] = str(path)
    return spec


def check(spec: Any, path: str = '<scenario>') -> None:
    """Raise ValueError if the scenario spec is malformed (keys, class, phases)."""
    if not isinstance(spec, dict):
        raise ValueError(f'{path}: not a mapping')
    unknown = set(spec) - TOP_KEYS - {'_path'}
    if unknown:
        raise ValueError(f'{path}: unknown keys {sorted(unknown)}')
    for key in ('name', 'class', 'purpose'):
        if key not in spec:
            raise ValueError(f"{path}: missing '{key}'")
    if spec['class'] not in CLASSES:
        raise ValueError(f"{path}: class must be one of {CLASSES}, got '{spec['class']}'")
    if ('phases' in spec) == ('replay' in spec):
        raise ValueError(f"{path}: needs exactly one of 'phases' and 'replay'")
    for i, item in enumerate(spec.get('phases', [])):
        if not isinstance(item, dict) or len(item) != 1:
            raise ValueError(f'{path}: phase {i} must be a mapping with one key')
        (kind, params), = item.items()
        if kind not in PHASE_KEYS:
            raise ValueError(f"{path}: phase {i}: unknown phase '{kind}'")
        params = params or {}
        unknown = set(params) - PHASE_KEYS[kind]
        if unknown:
            raise ValueError(f'{path}: phase {i} ({kind}): unknown keys {sorted(unknown)}')
        if kind == 'jump' and spec['class'] != 'S':
            raise ValueError(f'{path}: jump is not physical: class S only')
        if kind == 'jump' and not {'offset', 'turn'} & set(params):
            raise ValueError(f'{path}: phase {i} (jump): needs offset or turn')


@dataclass
class Resolved:
    """A scenario with every value drawn: rebuildable without the sampler."""

    name: str
    cls: str
    purpose: str
    seed: int
    attempt: int
    region: str
    rest: List[float]
    sampled: Dict[str, Any] = field(default_factory=dict)
    units: List[Dict[str, Any]] = field(default_factory=list)
    events: List[Dict[str, Any]] = field(default_factory=list)
    present: List[Tuple[float, float]] = field(default_factory=list)
    replay: Optional[Dict[str, Any]] = None

    def source(self):
        """Motion source with sample(t), end_time, events, events_between(), physical."""
        if self.replay is not None:
            return Replay(self.replay['file'], speed=self.replay['speed'],
                          offset=self.replay['offset'])
        tl = Timeline(self.rest)
        for u in self.units:
            tl.add(Unit(u['start'], u['duration'], u['displacement'], profile=u['profile'],
                        warp=u['warp'], physical=u['physical'], label=u['label'],
                        rotation=u.get('rotation', [0.0, 0.0, 0.0])))
        for e in self.events:
            tl.add_event(e['t'], e['kind'], **e['data'])
        return tl

    def to_dict(self) -> Dict[str, Any]:
        """Plain dictionary (JSON-serialisable)."""
        return {
            'name': self.name, 'class': self.cls, 'purpose': self.purpose, 'seed': self.seed,
            'attempt': self.attempt, 'region': self.region, 'rest': self.rest,
            'sampled': self.sampled, 'units': self.units, 'events': self.events,
            'present': [list(p) for p in self.present], 'replay': self.replay,
        }

    def to_json(self) -> str:
        """JSON text of to_dict()."""
        return json.dumps(self.to_dict(), sort_keys=True)

    @staticmethod
    def from_dict(d: Mapping[str, Any]) -> 'Resolved':
        """Inverse of to_dict()."""
        return Resolved(
            name=d['name'], cls=d['class'], purpose=d['purpose'], seed=d['seed'],
            attempt=d['attempt'], region=d['region'], rest=list(d['rest']),
            sampled=dict(d['sampled']), units=list(d['units']), events=list(d['events']),
            present=[tuple(p) for p in d['present']], replay=d.get('replay'))


def resolve(scenario: Union[str, Path, Mapping[str, Any]], seed: int = 0,
            regions: Optional[Mapping[str, Region]] = None) -> Resolved:
    """Draw a valid instance of the scenario (see the module docstring)."""
    if isinstance(scenario, Mapping):
        spec = dict(scenario)
        check(spec, spec.get('_path', '<scenario>'))
    else:
        spec = load(scenario)
    regions = regions if regions is not None else load_regions()
    region_name = spec.get('region', 'default')
    if region_name not in regions:
        raise ValueError(f"unknown region '{region_name}'")
    region = regions[region_name]
    problems: List[str] = []
    for attempt in range(MAX_ATTEMPTS):
        rng = np.random.default_rng([int(seed), attempt])
        resolved = _draw(spec, rng, region, int(seed), attempt)
        source = resolved.source()
        problems = region.violations(source, resolved.present,
                                     physical=source.physical and resolved.replay is None)
        if not problems:
            return resolved
    raise ValueError(f"{spec['name']}: no valid draw in {MAX_ATTEMPTS} attempts; last: "
                     f'{problems}')


def _draw(spec: Mapping[str, Any], rng: np.random.Generator, region: Region, seed: int,
          attempt: int) -> Resolved:
    sampler = Sampler(rng, region.boxes())
    rest = sampler.vector(spec.get('rest', {'region': 'rest'}), 'rest')
    resolved = Resolved(name=spec['name'], cls=spec['class'], purpose=spec['purpose'],
                        seed=seed, attempt=attempt, region=region.name,
                        rest=[float(v) for v in rest])
    if 'replay' in spec:
        r = spec['replay']
        base = Path(spec.get('_path', '.')).parent
        resolved.replay = {
            'file': str((base / r['file']).resolve()),
            'speed': sampler.scalar(r.get('speed', 1.0), 'replay.speed'),
            'offset': [float(v) for v in sampler.vector(r.get('offset', [0.0, 0.0, 0.0]),
                                                        'replay.offset')],
        }
        resolved.sampled = sampler.record
        return resolved

    tl = Timeline(rest)
    t = 0.0
    pos = rest.copy()
    last_reach: Optional[Tuple[float, float]] = None
    tl.add_event(0.0, 'phase', name='start')
    for i, item in enumerate(spec['phases']):
        (kind, params), = item.items()
        params = params or {}
        key = f'phases[{i}].{kind}'
        if kind == 'wait':
            t += sampler.scalar(params.get('onset', 0.0), f'{key}.onset')
        elif kind == 'reach':
            to = sampler.vector(params.get('to', {'region': 'transfer'}), f'{key}.to')
            duration = sampler.scalar(params['duration'], f'{key}.duration')
            peak_at = sampler.scalar(params.get('peak_at', 0.5), f'{key}.peak_at')
            coefficient = sampler.scalar(params.get('scatter', 0.0), f'{key}.scatter')
            error = blocks.scatter_error(rng, coefficient, float(np.linalg.norm(to - pos)),
                                         duration)
            sampler.record[f'{key}.error'] = [float(v) for v in error]
            turn = (sampler.vector(params['turn'], f'{key}.turn') if 'turn' in params
                    else np.zeros(3))
            blocks.add_reach(tl, t, pos, to, duration, peak_at=peak_at, error=error,
                             correct=bool(params.get('correct', True)), rotation=turn)
            tl.add_event(t, 'phase', name='reach', target=[float(v) for v in to],
                         duration=duration,
                         peak_speed=1.875 * float(np.linalg.norm(to + error - pos)) / duration)
            last_reach = (t, duration)
            t += duration
            pos = to
        elif kind == 'change':
            if last_reach is None:
                raise ValueError(f'{key}: needs a reach before it')
            t_change = last_reach[0] + sampler.scalar(params['after_reach_start'],
                                                      f'{key}.after_reach_start')
            offset = sampler.vector(params['offset'], f'{key}.offset')
            duration = sampler.scalar(params['duration'], f'{key}.duration')
            new = pos + offset
            blocks.add_target_change(tl, t_change, pos, new, duration)
            tl.add_event(t_change, 'perturbation', type='target_change',
                         offset=[float(v) for v in offset], target=[float(v) for v in new])
            pos = new
            t = max(t, t_change + duration)
        elif kind == 'present':
            duration = sampler.scalar(params['duration'], f'{key}.duration')
            speed = sampler.scalar(params.get('drift_speed', 0.0), f'{key}.drift_speed')
            lo, hi = params.get('drift_unit_duration', [1.0, 2.0])
            tl.add_event(t, 'phase', name='present', position=[float(v) for v in pos])
            box = Box(pos - DRIFT_RADIUS, pos + DRIFT_RADIUS)
            net = blocks.add_drift(tl, rng, t, duration, speed, pos, box,
                                   unit_duration=(float(lo), float(hi)))
            if 'turn_drift_speed' in params:
                turn_speed = sampler.scalar(params['turn_drift_speed'],
                                            f'{key}.turn_drift_speed')
                rot = tl.rotation_vector(t)
                turn_box = Box(rot - TURN_DRIFT_RADIUS, rot + TURN_DRIFT_RADIUS)
                blocks.add_drift(tl, rng, t, duration, turn_speed, rot, turn_box,
                                 unit_duration=(float(lo), float(hi)), turn=True)
            resolved.present.append((t, t + duration))
            t += duration
            pos = pos + net
        elif kind == 'turn':
            rotation = sampler.vector(params['rotation'], f'{key}.rotation')
            duration = sampler.scalar(params['duration'], f'{key}.duration')
            peak_at = sampler.scalar(params.get('peak_at', 0.5), f'{key}.peak_at')
            blocks.add_turn(tl, t, rotation, duration, peak_at=peak_at)
            tl.add_event(t, 'phase', name='turn', rotation=[float(v) for v in rotation],
                         duration=duration,
                         peak_angular_speed=1.875 * float(np.linalg.norm(rotation)) / duration)
            t += duration
        elif kind == 'jump':
            offset = (sampler.vector(params['offset'], f'{key}.offset') if 'offset' in params
                      else np.zeros(3))
            turn = (sampler.vector(params['turn'], f'{key}.turn') if 'turn' in params
                    else np.zeros(3))
            blocks.add_jump(tl, t, offset, rotation=turn)
            data = {'offset': [float(v) for v in offset]}
            if 'turn' in params:
                data['turn'] = [float(v) for v in turn]
            tl.add_event(t, 'perturbation', type='jump', **data)
            pos = pos + offset
        elif kind == 'withdraw':
            to = sampler.vector(params.get('to', {'region': 'rest'}), f'{key}.to')
            duration = sampler.scalar(params['duration'], f'{key}.duration')
            # Turning by -phi undoes the orientation exp(phi) the hand has now. A minimum-jerk turn
            # by angle a over T peaks at 1.875 a / T: a turn too large for the reach's duration
            # gets its own, longer unit (position and turn start together).
            back = -tl.rotation_vector(t)
            turn_duration = 1.875 * float(np.linalg.norm(back)) / WITHDRAW_TURN_SPEED
            if turn_duration > duration:
                blocks.add_reach(tl, t, pos, to, duration, label='withdraw')
                blocks.add_turn(tl, t, back, turn_duration, label='withdraw turn')
                tl.add_event(t, 'phase', name='withdraw', target=[float(v) for v in to],
                             turn_duration=turn_duration)
            else:
                blocks.add_reach(tl, t, pos, to, duration, label='withdraw', rotation=back)
                tl.add_event(t, 'phase', name='withdraw', target=[float(v) for v in to])
            t += max(duration, turn_duration)
            pos = to
    tl.add_event(max(t, tl.end_time), 'end')
    resolved.sampled = sampler.record
    resolved.units = [{'start': u.start, 'duration': u.duration,
                       'displacement': [float(v) for v in u.displacement],
                       'rotation': [float(v) for v in u.rotation],
                       'profile': u.profile, 'warp': u.warp, 'physical': u.physical,
                       'label': u.label} for u in tl.units]
    resolved.events = [{'t': e.t, 'kind': e.kind, 'data': e.data} for e in tl.events]
    return resolved
