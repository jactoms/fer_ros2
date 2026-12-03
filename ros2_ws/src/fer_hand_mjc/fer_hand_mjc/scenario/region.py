"""
The handover region: where the simulated hand may be, and the robot-side limits it must respect.

All positions are in the hand's world frame, which hand_mjc.launch.py links to the robot base by an
identity transform. A region (regions.yaml) has:
  transfer        box of transfer points (where the hand presents)
  rest            box of rest points (the receiver's hand near the body, before the reach)
  follow_box      fer_moveit follow_workspace_min/max: where the gripper may follow
  follow_reach    optional {center: [x, y, z], radius: r}: fer_moveit follow_workspace_reach_*
                  (the gripper goal must also lie within r of center; default none)
  gripper_offset  the gripper above the hand (Follow goal offset)
  keepout_radius  the hand stays this far from the robot's base axis (x-y distance)
  z_min           lowest allowed hand height
  max_speed       sanity limit for physical (human-like) motion, m/s
  max_angular_speed  the same for turning, rad/s (optional, default no limit)
  max_turn        bound on the hand's turn from the rest orientation, rad, one value per world
                  axis [x forearm, y wrist flexion/extension, z vertical], on the components of
                  the rotation vector (physical motion only; optional, default no bound)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Mapping, Optional, Sequence, Tuple

from fer_hand_mjc.scenario.rotation import rotvec_from_quat
import numpy as np


@dataclass(frozen=True)
class Box:
    """Axis-aligned box."""

    lo: np.ndarray
    hi: np.ndarray

    @staticmethod
    def from_spec(spec: Mapping, name: str) -> 'Box':
        """Box from {min: [x, y, z], max: [x, y, z]}."""
        lo = np.asarray(spec['min'], float)
        hi = np.asarray(spec['max'], float)
        if lo.shape != (3,) or hi.shape != (3,) or np.any(lo > hi):
            raise ValueError(f'{name}: needs 3-element min <= max')
        return Box(lo, hi)

    def contains(self, p: Sequence[float], tol: float = 1e-9) -> bool:
        """Tell whether p lies in the box (with a small tolerance)."""
        p = np.asarray(p, float)
        return bool(np.all(p >= self.lo - tol) and np.all(p <= self.hi + tol))

    def sample(self, rng: np.random.Generator) -> np.ndarray:
        """Uniform point in the box."""
        return rng.uniform(self.lo, self.hi)

    def expanded(self, margin: float) -> 'Box':
        """Return the box grown by margin on every side."""
        return Box(self.lo - margin, self.hi + margin)


@dataclass(frozen=True)
class Region:
    """See the module docstring."""

    name: str
    transfer: Box
    rest: Box
    follow_box: Box
    gripper_offset: np.ndarray
    keepout_radius: float
    z_min: float
    max_speed: float
    max_angular_speed: float = math.inf
    max_turn: Optional[np.ndarray] = None
    follow_reach: Optional[Tuple[np.ndarray, float]] = None

    @staticmethod
    def from_spec(name: str, spec: Mapping) -> 'Region':
        """Region from one entry of regions.yaml."""
        offset = np.asarray(spec['gripper_offset'], float)
        if offset.shape != (3,):
            raise ValueError(f'{name}.gripper_offset needs 3 elements')
        return Region(
            name=name,
            transfer=Box.from_spec(spec['transfer'], f'{name}.transfer'),
            rest=Box.from_spec(spec['rest'], f'{name}.rest'),
            follow_box=Box.from_spec(spec['follow_box'], f'{name}.follow_box'),
            gripper_offset=offset,
            keepout_radius=float(spec['keepout_radius']),
            z_min=float(spec['z_min']),
            max_speed=float(spec['max_speed']),
            max_angular_speed=float(spec.get('max_angular_speed', math.inf)),
            max_turn=Region._turn_bound(spec.get('max_turn'), name),
            follow_reach=Region._reach(spec.get('follow_reach'), name),
        )

    @staticmethod
    def _reach(value, name: str) -> Optional[Tuple[np.ndarray, float]]:
        if value is None:
            return None
        center = np.asarray(value['center'], float)
        radius = float(value['radius'])
        if center.shape != (3,) or not np.all(np.isfinite(center)) or not radius > 0.0:
            raise ValueError(f'{name}.follow_reach needs center (3 values) and radius > 0')
        return center, radius

    def follow_contains(self, goal: Sequence[float]) -> bool:
        """Tell whether a gripper goal lies in the Follow workspace (box and reach limit)."""
        goal = np.asarray(goal, float)
        if not self.follow_box.contains(goal):
            return False
        if self.follow_reach is None:
            return True
        center, radius = self.follow_reach
        return bool(np.linalg.norm(goal - center) <= radius + 1e-9)

    @staticmethod
    def _turn_bound(value, name: str) -> Optional[np.ndarray]:
        if value is None:
            return None
        bound = np.asarray(value, float)
        if bound.shape != (3,) or not np.all(np.isfinite(bound)) or np.any(bound <= 0.0):
            raise ValueError(f'{name}.max_turn needs 3 values > 0 (rad)')
        return bound

    def boxes(self):
        """Named boxes for {region: <name>} specs."""
        return {'transfer': self.transfer.sample, 'rest': self.rest.sample}

    def violations(self, source, present: Sequence[Tuple[float, float]], physical: bool,
                   dt: float = 0.01) -> List[str]:
        """
        Check a motion source (anything with sample(t) and end_time) against the region.

        present: time intervals in which the hand presents; there, the gripper goal (hand +
        gripper_offset) must lie in follow_box. Always: keep-out, z_min; for physical motion
        also max_speed, max_angular_speed and max_turn. Returns one message per kind of
        violation (empty: all fine). gripper_offset is taken in the world frame, as Follow's HOLD
        mode does for a hand that starts at the rest orientation.
        """
        found = {}
        n = max(2, int(math.ceil(source.end_time / dt)) + 2)
        for t in np.linspace(0.0, source.end_time + dt, n):
            s = source.sample(t)
            p = s.position
            if math.hypot(p[0], p[1]) <= self.keepout_radius:
                found.setdefault('keepout', f't={t:.2f}: hand within keepout_radius of the base')
            if p[2] < self.z_min:
                found.setdefault('z_min', f't={t:.2f}: hand below z_min ({p[2]:.3f} m)')
            if physical and np.linalg.norm(s.velocity) > self.max_speed:
                found.setdefault('speed', f't={t:.2f}: hand faster than max_speed')
            if physical and np.linalg.norm(s.angular_velocity) > self.max_angular_speed:
                found.setdefault('angular_speed',
                                 f't={t:.2f}: hand turns faster than max_angular_speed')
            if physical and self.max_turn is not None and \
                    np.any(np.abs(rotvec_from_quat(s.orientation)) > self.max_turn + 1e-9):
                found.setdefault('turn', f't={t:.2f}: hand turned further than max_turn')
            if any(a <= t <= b for a, b in present) and \
                    not self.follow_contains(p + self.gripper_offset):
                found.setdefault('follow_box',
                                 f't={t:.2f}: gripper goal outside follow_box while presenting')
        return list(found.values())
