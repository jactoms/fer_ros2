"""
Recorded hand trajectories as a motion source, with time scaling.

File format `fer_hand_replay v1` (CSV, fixed now so that recordings and public datasets are
converted to it once, S5/S10):

  # fer_hand_replay v1
  # frame: world            (the hand's world frame = robot base)
  # units: m, s
  # rate_hz: 120            (optional, nominal)
  # source: <free text>     (optional: dataset, subject, trial, conversion)
  t,x,y,z                   (or t,x,y,z,qx,qy,qz,qw: with the hand orientation, world frame)
  0.000,0.80,0.00,0.15
  ...

t strictly increasing (s), positions in m. A replay starts at its first sample (time 0) and holds
the last one after its end. speed > 1 plays faster (x2 = twice as fast), offset shifts it.
Velocity and acceleration come from the samples by finite differences, interpolated linearly.
The orientation is interpolated by slerp, its angular velocity from consecutive samples; without
orientation columns the hand keeps the rest orientation (the world frame's).
"""
from __future__ import annotations

from pathlib import Path
from typing import Dict, Iterable, Optional, Sequence, Union

from fer_hand_mjc.scenario.events import Event
from fer_hand_mjc.scenario.rotation import quat_conjugate, quat_multiply, rotvec_from_quat, slerp
from fer_hand_mjc.scenario.timeline import State
import numpy as np

FORMAT = 'fer_hand_replay v1'


def read_replay(path: Union[str, Path], with_orientation: bool = False):
    """
    Header dict, times (N,) and positions (N, 3) of a replay file.

    with_orientation: also the orientations (N, 4) (x, y, z, w), or None if the file has none.
    """
    header: Dict[str, str] = {}
    lines = Path(path).read_text().splitlines()
    if not lines or lines[0].strip() != f'# {FORMAT}':
        raise ValueError(f"{path}: first line must be '# {FORMAT}'")
    body = []
    for line in lines[1:]:
        if line.startswith('#'):
            key, _, value = line[1:].partition(':')
            header[key.strip()] = value.strip()
        elif line.strip():
            body.append(line)
    for key in ('frame', 'units'):
        if key not in header:
            raise ValueError(f"{path}: header needs '# {key}: ...'")
    if header['units'].replace(' ', '') != 'm,s':
        raise ValueError(f'{path}: units must be "m, s"')
    columns = [c.strip() for c in body[0].split(',')] if body else []
    if columns not in (['t', 'x', 'y', 'z'], ['t', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']):
        raise ValueError(f'{path}: columns must be t,x,y,z[,qx,qy,qz,qw]')
    data = np.array([[float(v) for v in row.split(',')] for row in body[1:]])
    if data.ndim != 2 or len(data) < 2:
        raise ValueError(f'{path}: needs at least 2 samples')
    t = data[:, 0]
    if np.any(np.diff(t) <= 0.0):
        raise ValueError(f'{path}: t must be strictly increasing')
    if not with_orientation:
        return header, t - t[0], data[:, 1:4]
    q = None
    if data.shape[1] == 8:
        q = data[:, 4:8]
        norms = np.linalg.norm(q, axis=1)
        if np.any(norms < 1e-6):
            raise ValueError(f'{path}: quaternion of zero length')
        q = q / norms[:, None]
        for i in range(1, len(q)):  # the same hemisphere as the sample before: no 360 deg flips
            if np.dot(q[i], q[i - 1]) < 0.0:
                q[i] = -q[i]
    return header, t - t[0], data[:, 1:4], q


def write_replay(path: Union[str, Path], t: Sequence[float], positions: Sequence[Sequence[float]],
                 frame: str = 'world', source: str = '',
                 rate_hz: Optional[float] = None,
                 orientations: Optional[Sequence[Sequence[float]]] = None) -> None:
    """Write positions (N, 3) and optional orientations (N, 4: x, y, z, w) at times t (N,)."""
    t = np.asarray(t, float)
    p = np.asarray(positions, float)
    if p.shape != (len(t), 3):
        raise ValueError('positions must have shape (len(t), 3)')
    q = None if orientations is None else np.asarray(orientations, float)
    if q is not None and q.shape != (len(t), 4):
        raise ValueError('orientations must have shape (len(t), 4)')
    lines = [f'# {FORMAT}', f'# frame: {frame}', '# units: m, s']
    if rate_hz is not None:
        lines.append(f'# rate_hz: {rate_hz:g}')
    if source:
        lines.append(f'# source: {source}')
    if q is None:
        lines.append('t,x,y,z')
        lines += [f'{ti:.6f},{x:.6f},{y:.6f},{z:.6f}' for ti, (x, y, z) in zip(t, p)]
    else:
        lines.append('t,x,y,z,qx,qy,qz,qw')
        lines += [f'{ti:.6f},{x:.6f},{y:.6f},{z:.6f},' + ','.join(f'{c:.9f}' for c in qi)
                  for ti, (x, y, z), qi in zip(t, p, q)]
    Path(path).write_text('\n'.join(lines) + '\n')


class Replay:
    """A replay file as a motion source (same interface as Timeline)."""

    physical = True

    def __init__(self, path: Union[str, Path], speed: float = 1.0,
                 offset: Sequence[float] = (0.0, 0.0, 0.0)) -> None:
        if not speed > 0.0:
            raise ValueError('replay speed must be > 0')
        self.header, self._t, p, self._q = read_replay(path, with_orientation=True)
        self._p = p + np.asarray(offset, float)
        self._v = np.gradient(self._p, self._t, axis=0)
        self._a = np.gradient(self._v, self._t, axis=0)
        if self._q is not None:
            # Angular velocity (world frame) between consecutive samples, at their midpoints.
            dt = np.diff(self._t)
            self._w = np.array([
                rotvec_from_quat(quat_multiply(self._q[i + 1], quat_conjugate(self._q[i]))) / dt[i]
                for i in range(len(dt))])
            self._t_mid = 0.5 * (self._t[1:] + self._t[:-1])
        self.speed = float(speed)
        self.end_time = float(self._t[-1]) / self.speed
        self.events = (Event(0.0, 'phase', {'name': 'replay'}), Event(self.end_time, 'end'))

    @property
    def rest(self) -> np.ndarray:
        """First recorded position."""
        return self._p[0].copy()

    def sample(self, t: float) -> State:
        """Hand state at scenario time t (before 0: first sample; after the end: last)."""
        tau = min(max(t, 0.0), self.end_time) * self.speed
        inside = 0.0 < t < self.end_time

        def interp(values):
            return np.array([np.interp(tau, self._t, values[:, i]) for i in range(3)])

        v = interp(self._v) * self.speed if inside else np.zeros(3)
        a = interp(self._a) * self.speed ** 2 if inside else np.zeros(3)
        if self._q is None:
            return State(float(t), interp(self._p), v, a, np.zeros(3))
        i = int(np.clip(np.searchsorted(self._t, tau, side='right') - 1, 0, len(self._t) - 2))
        u = float(np.clip((tau - self._t[i]) / (self._t[i + 1] - self._t[i]), 0.0, 1.0))
        q = slerp(self._q[i], self._q[i + 1], u)
        w = (np.array([np.interp(tau, self._t_mid, self._w[:, k]) for k in range(3)]) * self.speed
             if inside else np.zeros(3))
        return State(float(t), interp(self._p), v, a, np.zeros(3), q, w)

    def position(self, t: float) -> np.ndarray:
        """Hand position at time t."""
        return self.sample(t).position

    def events_between(self, t0: float, t1: float) -> Iterable[Event]:
        """Events with t0 < t <= t1."""
        return [e for e in self.events if t0 < e.t <= t1]
