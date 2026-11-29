"""
A timeline: the hand's rest position plus a set of units and events.

The hand position at time t is rest + the sum of all units at t (superposition). sample(t) is a
pure function of t: it does not depend on how often or in which order it is called, so the motion
is the same at any simulation step rate.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, List, Sequence, Tuple

from fer_hand_mjc.scenario.events import Event
from fer_hand_mjc.scenario.units import Unit
import numpy as np


@dataclass(frozen=True)
class State:
    """Hand state at time t: position (m), velocity, acceleration and jerk (per s, s^2, s^3)."""

    t: float
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    jerk: np.ndarray


class Timeline:
    """Rest position plus units and events; see the module docstring."""

    def __init__(self, rest: Sequence[float]) -> None:
        r = np.asarray(rest, dtype=float).reshape(-1)
        if r.shape != (3,):
            raise ValueError(f'rest needs 3 elements, got {r.size}')
        self._rest = r
        self._units: List[Unit] = []
        self._events: List[Event] = []

    @property
    def rest(self) -> np.ndarray:
        """Position before any unit starts."""
        return self._rest.copy()

    @property
    def units(self) -> Tuple[Unit, ...]:
        """All units, in the order added."""
        return tuple(self._units)

    @property
    def events(self) -> Tuple[Event, ...]:
        """All events, sorted by time."""
        return tuple(sorted(self._events))

    @property
    def physical(self) -> bool:
        """Tell whether the timeline is free of jump units; classes N and P must be."""
        return all(u.physical for u in self._units)

    @property
    def end_time(self) -> float:
        """Scenario length: the later of the last unit's end and the last event (0 if none)."""
        return max([u.end for u in self._units] + [e.t for e in self._events], default=0.0)

    def add(self, unit: Unit) -> Unit:
        """Add a unit; returns it."""
        self._units.append(unit)
        return unit

    def add_event(self, t: float, kind: str, **data) -> Event:
        """Add an event at time t; returns it."""
        event = Event(float(t), kind, dict(data))
        self._events.append(event)
        return event

    def sample(self, t: float) -> State:
        """Hand state at time t."""
        p = self._rest.copy()
        v = np.zeros(3)
        a = np.zeros(3)
        j = np.zeros(3)
        for unit in self._units:
            dp, dv, da, dj = unit.state(t)
            p += dp
            v += dv
            a += da
            j += dj
        return State(float(t), p, v, a, j)

    def position(self, t: float) -> np.ndarray:
        """Hand position at time t."""
        return self.sample(t).position

    def events_between(self, t0: float, t1: float) -> Iterable[Event]:
        """Events with t0 < t <= t1, sorted: the ones to publish when time advances t0 -> t1."""
        return [e for e in self.events if t0 < e.t <= t1]
