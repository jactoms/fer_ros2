"""
Kinematic stand-in for mjc_sim.RealTimeSim, without MuJoCo.

For a computer without MuJoCo, e.g. the Orin, whose image has none. The hand is a mocap body:
MuJoCo only places it where the motion says, so its pose needs no physics. KinematicSim keeps what
the node uses from RealTimeSim and nothing else:

- the same clock: `now` (the node's ROS clock; default the wall clock), steps of the scene's
  timestep, the same stall rule (more than 0.1 s behind: skip ahead instead of catching up);
- the same order: before_step() places the mocap bodies, then the step; the body pose read
  afterwards is the mocap pose of the last step (as MuJoCo's body pose after mj_step);
- the same scene file: timestep, mocap bodies and their geoms (box and sphere) are read from the
  MJCF, so the RViz marker has the same shape and colour;
- no viewer (start() logs that) and no collisions (the hand has none).

Read from the MJCF: <include file>, <option timestep>, <material name rgba>, and of each <body
mocap="true">: name, pos, quat and its <geom> elements (type box or sphere, size, pos, quat,
material or rgba). Other ways to write an orientation (euler, axisangle, ...) are refused.
"""
from __future__ import annotations

import os
import time
from types import SimpleNamespace
from typing import Callable, Dict, List, Tuple
import xml.etree.ElementTree as ET

import numpy as np

DEFAULT_TIMESTEP = 0.002  # MuJoCo's default <option timestep>
DEFAULT_RGBA = (0.5, 0.5, 0.5, 1.0)  # MuJoCo's default geom colour
ORIENTATION_ATTRS = ('euler', 'axisangle', 'xyaxes', 'zaxis', 'fromto')


def _floats(text: str, n: int, what: str) -> Tuple[float, ...]:
    values = tuple(float(v) for v in text.split())
    if len(values) != n:
        raise ValueError(f'{what}: {n} numbers expected, got {text!r}')
    return values


def _normalized(quat_wxyz) -> np.ndarray:
    q = np.asarray(quat_wxyz, dtype=float)
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        raise ValueError('quaternion of zero length')
    return q / norm


def _load(path: str, roots: List[ET.Element]) -> None:
    """Parse path and every <include> in it, in order (paths relative to the including file)."""
    root = ET.parse(path).getroot()
    roots.append(root)
    for inc in root.iter('include'):
        _load(os.path.join(os.path.dirname(path), inc.get('file')), roots)


class KinematicSim:
    """The hand scene stepped along a clock without physics; same interface as RealTimeSim."""

    def __init__(self, model_path: str, before_step: Callable[[], None],
                 now: Callable[[], float] = time.monotonic) -> None:
        roots: List[ET.Element] = []
        _load(model_path, roots)
        timestep = DEFAULT_TIMESTEP
        materials: Dict[str, Tuple[float, ...]] = {}
        bodies = []
        for root in roots:
            for option in root.iter('option'):
                if option.get('timestep'):
                    timestep = float(option.get('timestep'))
            for mat in root.iter('material'):
                materials[mat.get('name')] = _floats(mat.get('rgba', '1 1 1 1'), 4, 'rgba')
            for body in root.iter('body'):
                if body.get('mocap', 'false') == 'true':
                    bodies.append(body)
        self.model = SimpleNamespace(opt=SimpleNamespace(timestep=timestep))
        self._names = [b.get('name') for b in bodies]
        self._shapes = [self._geoms(b, materials) for b in bodies]
        n = len(bodies)
        pos = np.zeros((n, 3))
        quat = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))
        for i, body in enumerate(bodies):
            self._refuse_orientation(body)
            pos[i] = _floats(body.get('pos', '0 0 0'), 3, f"body '{self._names[i]}' pos")
            quat[i] = _normalized(_floats(body.get('quat', '1 0 0 0'), 4, 'body quat'))
        # data: the fields of MuJoCo's MjData the node touches (time, mocap_pos, mocap_quat)
        self.data = SimpleNamespace(time=0.0, mocap_pos=pos.copy(), mocap_quat=quat.copy())
        self._xpos, self._xquat = pos.copy(), quat.copy()
        self._before_step = before_step
        self._now = now
        self._t0 = now()

    @staticmethod
    def _refuse_orientation(element: ET.Element) -> None:
        used = [a for a in ORIENTATION_ATTRS if element.get(a) is not None]
        if used:
            raise ValueError(f"<{element.tag} name='{element.get('name')}'>: {used[0]} is not "
                             'supported by the kinematic backend (use pos and quat)')

    def _geoms(self, body: ET.Element, materials) -> List[Tuple]:
        shapes = []
        for geom in body.findall('geom'):
            self._refuse_orientation(geom)
            kind = geom.get('type', 'sphere')
            size = [float(v) for v in geom.get('size', '0').split()]
            if kind == 'box':
                extent = tuple(2.0 * v for v in _floats(geom.get('size'), 3, 'box size'))
            elif kind == 'sphere':
                extent = (2.0 * size[0],) * 3
            else:
                raise ValueError(f"body '{body.get('name')}': only sphere and box geoms are "
                                 'supported')
            if geom.get('material') is not None:
                rgba = materials[geom.get('material')]
            else:
                rgba = _floats(geom.get('rgba'), 4, 'rgba') if geom.get('rgba') else DEFAULT_RGBA
            w, x, y, z = _normalized(_floats(geom.get('quat', '1 0 0 0'), 4, 'geom quat'))
            shapes.append((kind, extent, tuple(float(v) for v in rgba),
                           _floats(geom.get('pos', '0 0 0'), 3, 'geom pos'),
                           (float(x), float(y), float(z), float(w))))
        return shapes

    def mocap_body(self, name: str) -> Tuple[int, int]:
        """Body id and mocap id of a mocap body (here the same index)."""
        if name not in self._names:
            raise ValueError(f"model has no mocap body '{name}'")
        i = self._names.index(name)
        return i, i

    def shapes(self, body_id: int) -> List[Tuple]:
        """(kind, extent, rgba, position, orientation x/y/z/w) per geom, as RealTimeSim.shapes."""
        return list(self._shapes[body_id])

    def position(self, body_id: int) -> Tuple[float, float, float]:
        """Body position in the world frame."""
        return tuple(float(v) for v in self._xpos[body_id])

    def orientation(self, body_id: int) -> Tuple[float, float, float, float]:
        """Return the body orientation in the world frame, quaternion (x, y, z, w)."""
        w, x, y, z = (float(v) for v in self._xquat[body_id])
        return x, y, z, w

    def start(self, viewer: bool, logger) -> None:
        """Place the bodies at their mocap pose and start the clock (no viewer)."""
        self._update_pose()
        if viewer:
            logger.info('kinematic backend: no MuJoCo viewer (the hand shows in RViz)')
        self._t0 = self._now()

    def step(self) -> None:
        """Advance to the clock's time."""
        self._step_to(self._now() - self._t0)

    def close(self) -> None:
        """Release nothing: there is no viewer."""

    def _update_pose(self) -> None:
        self._xpos = np.array(self.data.mocap_pos, dtype=float)
        self._xquat = np.array([_normalized(q) for q in self.data.mocap_quat])

    def _step_to(self, wall: float) -> None:
        if wall - self.data.time > 0.1:  # stalled: skip ahead instead of catching up
            self._t0 += wall - self.data.time
            wall = self.data.time
        while self.data.time < wall:
            self._before_step()
            self._update_pose()
            self.data.time += self.model.opt.timestep
