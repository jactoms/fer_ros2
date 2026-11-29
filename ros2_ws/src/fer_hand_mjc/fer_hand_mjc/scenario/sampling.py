"""
Parameter specs of a scenario file and their seeded sampling.

Scalar spec: a number (fixed); {uniform: [lo, hi]}; {normal: [mean, sd], min: lo, max: hi}
(truncated by redrawing); {choice: [a, b, ...]}.
Vector spec (3 elements): a list of 3 scalar specs; {region: <box name>} (uniform in that box of
the region); {uniform_box: {min: [...], max: [...]}}; {norm: <scalar spec>, plane: xy | xyz}
(random direction in the plane, length from the spec).

Every drawn value is recorded under its name, so the resolved scenario lists all of them.
"""
from __future__ import annotations

import math
from typing import Any, Callable, Dict, Mapping, Sequence

import numpy as np


class Sampler:
    """Draws spec values from a numpy Generator and records them by name."""

    def __init__(self, rng: np.random.Generator,
                 boxes: Mapping[str, Callable[[np.random.Generator], np.ndarray]] = None
                 ) -> None:
        self.rng = rng
        self.record: Dict[str, Any] = {}
        self._boxes = dict(boxes or {})

    def scalar(self, spec: Any, name: str) -> float:
        """Draw one number from a scalar spec."""
        value = self._scalar(spec, name)
        self.record[name] = value
        return value

    def vector(self, spec: Any, name: str) -> np.ndarray:
        """Draw a 3-vector from a vector spec."""
        if isinstance(spec, (list, tuple)):
            if len(spec) != 3:
                raise ValueError(f'{name}: a vector needs 3 elements, got {len(spec)}')
            value = np.array([self._scalar(s, f'{name}[{i}]') for i, s in enumerate(spec)])
        elif isinstance(spec, Mapping) and set(spec) == {'region'}:
            box = spec['region']
            if box not in self._boxes:
                raise ValueError(f"{name}: unknown region box '{box}'")
            value = np.asarray(self._boxes[box](self.rng), float)
        elif isinstance(spec, Mapping) and set(spec) == {'uniform_box'}:
            lo = np.asarray(spec['uniform_box']['min'], float)
            hi = np.asarray(spec['uniform_box']['max'], float)
            if lo.shape != (3,) or hi.shape != (3,) or np.any(lo > hi):
                raise ValueError(f'{name}: uniform_box needs 3-element min <= max')
            value = self.rng.uniform(lo, hi)
        elif isinstance(spec, Mapping) and 'norm' in spec and set(spec) <= {'norm', 'plane'}:
            length = self._scalar(spec['norm'], f'{name}.norm')
            plane = spec.get('plane', 'xy')
            if plane == 'xy':
                angle = self.rng.uniform(0.0, 2.0 * math.pi)
                direction = np.array([math.cos(angle), math.sin(angle), 0.0])
            elif plane == 'xyz':
                direction = self.rng.normal(size=3)
                direction /= np.linalg.norm(direction)
            else:
                raise ValueError(f"{name}: plane must be 'xy' or 'xyz', got '{plane}'")
            value = length * direction
        else:
            raise ValueError(f'{name}: not a vector spec: {spec!r}')
        self.record[name] = [float(v) for v in value]
        return value

    def _scalar(self, spec: Any, name: str) -> float:
        if isinstance(spec, bool):
            raise ValueError(f'{name}: not a number: {spec!r}')
        if isinstance(spec, (int, float)):
            return float(spec)
        if not isinstance(spec, Mapping):
            raise ValueError(f'{name}: not a scalar spec: {spec!r}')
        if set(spec) == {'uniform'}:
            lo, hi = _pair(spec['uniform'], name)
            return float(self.rng.uniform(lo, hi))
        if set(spec) == {'choice'}:
            options = spec['choice']
            if not isinstance(options, Sequence) or not options:
                raise ValueError(f'{name}: choice needs a non-empty list')
            return float(options[self.rng.integers(len(options))])
        if 'normal' in spec and set(spec) <= {'normal', 'min', 'max'}:
            mean, sd = _pair(spec['normal'], name, ordered=False)
            lo = float(spec.get('min', -math.inf))
            hi = float(spec.get('max', math.inf))
            if sd < 0.0 or lo > hi:
                raise ValueError(f'{name}: normal needs sd >= 0 and min <= max')
            for _ in range(1000):
                value = float(self.rng.normal(mean, sd))
                if lo <= value <= hi:
                    return value
            raise ValueError(f'{name}: truncated normal: no value in [{lo}, {hi}]')
        raise ValueError(f'{name}: unknown scalar spec: {spec!r}')


def _pair(values: Any, name: str, ordered: bool = True):
    if not isinstance(values, Sequence) or len(values) != 2:
        raise ValueError(f'{name}: needs a list of 2 numbers, got {values!r}')
    a, b = float(values[0]), float(values[1])
    if ordered and a > b:
        raise ValueError(f'{name}: lower bound above upper bound: {values!r}')
    return a, b
