"""
A timeline: the hand's rest position plus a set of units and events.

The hand position at time t is rest + the sum of all units at t (superposition). Its orientation
starts at the world frame's and each unit turns it by its rotation vector R * f(tau) about a fixed
world axis, the units applied in the order of their start (a later unit turns the hand as the
earlier ones left it): every unit is an exact turn by its angle, also when turns about different
axes follow each other or overlap. sample(t) is a pure function of t: it does not depend on how
often or in which order it is called, so the motion is the same at any simulation step rate.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, List, Sequence, Tuple

from fer_hand_mjc.scenario.events import Event
from fer_hand_mjc.scenario.rotation import (matrix_from_quat, quat_from_rotvec, quat_multiply,
                                            rotvec_from_quat)
from fer_hand_mjc.scenario.units import Unit
import numpy as np


def _identity() -> np.ndarray:
    return np.array([0.0, 0.0, 0.0, 1.0])


@dataclass(frozen=True)
class State:
    """
    Hand state at time t.

    position (m), velocity, acceleration and jerk (per s, s^2, s^3); orientation as a quaternion
    (x, y, z, w) and angular velocity (rad/s), both in the world frame.
    """

    t: float
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    jerk: np.ndarray
    orientation: np.ndarray = field(default_factory=_identity)
    angular_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))


class Timeline:
    """Rest position plus units and events; see the module docstring."""

    def __init__(self, rest: Sequence[float]) -> None:
        r = np.asarray(rest, dtype=float).reshape(-1)
        if r.shape != (3,):
            raise ValueError(f'rest needs 3 elements, got {r.size}')
        self._rest = r
        self._units: List[Unit] = []
        self._turning: List[Unit] = []  # units with a rotation, in the order of their start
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
        if np.any(unit.rotation != 0.0):
            self._turning.append(unit)
            self._turning.sort(key=lambda u: u.start)  # stable: same start, order added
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
        q, w = self._orientation(t)
        return State(float(t), p, v, a, j, q, w)

    def rotation_vector(self, t: float) -> np.ndarray:
        """Return the hand orientation at time t as a rotation vector (rad, world frame)."""
        return rotvec_from_quat(self._orientation(t)[0])

    def _orientation(self, t: float) -> Tuple[np.ndarray, np.ndarray]:
        """Return the orientation (x, y, z, w) and angular velocity (world frame) at time t."""
        q = np.array([0.0, 0.0, 0.0, 1.0])
        w = np.zeros(3)
        # Each turn E = exp(R f) acts on what the earlier ones left: q <- E q. Its angular
        # velocity is R f' (a turn about a fixed axis); the earlier ones' turns with E.
        for unit in self._turning:
            if t < unit.start:
                break  # this and all later ones have not started (a jump acts from its start)
            r, r_rate = unit.turn(t)
            e = quat_from_rotvec(r)
            q = quat_multiply(e, q)
            w = matrix_from_quat(e) @ w + r_rate
        return q, w

    def position(self, t: float) -> np.ndarray:
        """Hand position at time t."""
        return self.sample(t).position

    def events_between(self, t0: float, t1: float) -> Iterable[Event]:
        """Events with t0 < t <= t1, sorted: the ones to publish when time advances t0 -> t1."""
        return [e for e in self.events if t0 < e.t <= t1]
