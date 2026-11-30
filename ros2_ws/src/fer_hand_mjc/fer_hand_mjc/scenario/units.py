"""
Minimum-jerk units: the one building block of the simulated hand's motion.

A unit moves the hand by a displacement D, starting at time `start` and lasting `duration` T.
With tau = (t - start) / T clamped to [0, 1], the hand moves by D * f(tau):

  minjerk:  f = s(w(tau)),  s(u) = 10u^3 - 15u^4 + 6u^5          (Flash & Hogan 1985)
            w(tau) = tau + warp * tau * (1 - tau), |warp| < 1     (shifts the speed peak)
  bump:     f = 64 tau^3 (1 - tau)^3                              (out and back; peak 1 at 1/2)
  jump:     duration 0, a step at `start`; not physical, stress scenarios only

Every minjerk and bump unit starts and ends at rest (velocity and acceleration 0) and has bounded
jerk, so any sum of them is smooth (superposition: Flash & Henis 1991; overlapping
sub-movements: Lee et al. 1997). Position, velocity, acceleration and jerk are analytic.

A unit can also turn the hand: by the rotation vector R * f(tau) (R = axis * angle, rad, world
frame), with the same shape, so a turn of the forearm during a reach is the same unit as the
reach (timeline.py composes the turns).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Sequence, Tuple

import numpy as np

PROFILES = ('minjerk', 'bump')
MAX_WARP = 0.95  # |warp| < 1 keeps w increasing; 0.95 gives a speed peak at k = 0.27 ... 0.73

# Derivatives of f (or of s) with respect to tau: value, first, second, third.
Derivs = Tuple[float, float, float, float]


def min_jerk(u: float) -> Derivs:
    """Minimum-jerk shape s(u) and its first three derivatives, for u in [0, 1]."""
    return (
        u ** 3 * (10.0 - 15.0 * u + 6.0 * u * u),
        30.0 * u * u * (1.0 - u) ** 2,
        60.0 * u * (1.0 - u) * (1.0 - 2.0 * u),
        60.0 - 360.0 * u + 360.0 * u * u,
    )


def warped_min_jerk(tau: float, warp: float) -> Derivs:
    """s(w(tau)) with w(tau) = tau + warp * tau * (1 - tau), and its derivatives."""
    w = tau + warp * tau * (1.0 - tau)
    w1 = 1.0 + warp * (1.0 - 2.0 * tau)
    w2 = -2.0 * warp
    s0, s1, s2, s3 = min_jerk(w)
    return (
        s0,
        s1 * w1,
        s2 * w1 * w1 + s1 * w2,
        s3 * w1 ** 3 + 3.0 * s2 * w1 * w2,  # w''' = 0
    )


def bump(tau: float) -> Derivs:
    """Out-and-back shape 64 tau^3 (1 - tau)^3 and its derivatives, for tau in [0, 1]."""
    g = tau * (1.0 - tau)
    g1 = 1.0 - 2.0 * tau
    return (
        64.0 * g ** 3,
        192.0 * g * g * g1,
        384.0 * g * g1 * g1 - 384.0 * g * g,
        384.0 * g1 ** 3 - 2304.0 * g * g1,
    )


def peak_position(warp: float) -> float:
    """Fraction k of the duration at which a warped minimum-jerk unit reaches its peak speed."""
    # The speed s'(w) * w' is unimodal on [0, 1]: golden-section search for its maximum.
    a, b = 0.0, 1.0
    ratio = (math.sqrt(5.0) - 1.0) / 2.0
    for _ in range(80):
        c = b - ratio * (b - a)
        d = a + ratio * (b - a)
        if warped_min_jerk(c, warp)[1] > warped_min_jerk(d, warp)[1]:
            b = d
        else:
            a = c
    return 0.5 * (a + b)


def warp_for_peak(k: float) -> float:
    """Warp that puts the peak speed at fraction k of the duration (0.5 for no warp)."""
    k_lo, k_hi = peak_position(MAX_WARP), peak_position(-MAX_WARP)
    if not k_lo <= k <= k_hi:
        raise ValueError(f'peak position k must be within [{k_lo:.3f}, {k_hi:.3f}], got {k}')
    lo, hi = -MAX_WARP, MAX_WARP  # peak_position falls as the warp grows
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if peak_position(mid) > k:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


@dataclass(frozen=True)
class Unit:
    """
    One movement unit; see the module docstring.

    displacement: the net move for minjerk and jump, the peak offset for bump (which returns to
    zero). physical: False only for jumps (duration 0); a physical unit must have duration > 0.
    """

    start: float
    duration: float
    displacement: np.ndarray = field(repr=False)
    profile: str = 'minjerk'
    warp: float = 0.0
    physical: bool = True
    label: str = ''
    rotation: np.ndarray = field(default_factory=lambda: np.zeros(3), repr=False)

    def __post_init__(self) -> None:
        d = np.asarray(self.displacement, dtype=float).reshape(-1)
        if d.shape != (3,):
            raise ValueError(f'displacement needs 3 elements, got {d.size}')
        object.__setattr__(self, 'displacement', d)
        r = np.asarray(self.rotation, dtype=float).reshape(-1)
        if r.shape != (3,) or not np.all(np.isfinite(r)):
            raise ValueError(f'rotation needs 3 finite elements, got {r.size}')
        object.__setattr__(self, 'rotation', r)
        if self.profile not in PROFILES:
            raise ValueError(f"profile must be one of {PROFILES}, got '{self.profile}'")
        if not math.isfinite(self.start):
            raise ValueError('start must be finite')
        if not self.duration >= 0.0:
            raise ValueError('duration must be >= 0')
        if self.duration == 0.0 and (self.physical or self.profile != 'minjerk'):
            raise ValueError('a duration of 0 is a jump: profile minjerk and physical=False')
        if self.duration > 0.0 and not self.physical:
            raise ValueError('physical=False is only for jumps (duration 0)')
        if not abs(self.warp) <= MAX_WARP:
            raise ValueError(f'|warp| must be <= {MAX_WARP}')
        if self.warp != 0.0 and self.profile != 'minjerk':
            raise ValueError('warp applies to minjerk units only')

    @property
    def end(self) -> float:
        """Time at which the unit is complete."""
        return self.start + self.duration

    def shape(self, t: float) -> Derivs:
        """Return f and its first three time derivatives (1/s, 1/s^2, 1/s^3) at time t."""
        if self.duration == 0.0:
            return (1.0 if t >= self.start else 0.0), 0.0, 0.0, 0.0
        tau = (t - self.start) / self.duration
        if tau <= 0.0 or tau >= 1.0:
            done = tau >= 1.0 and self.profile == 'minjerk'
            return (1.0 if done else 0.0), 0.0, 0.0, 0.0
        if self.profile == 'bump':
            f0, f1, f2, f3 = bump(tau)
        else:
            f0, f1, f2, f3 = warped_min_jerk(tau, self.warp)
        T = self.duration
        return f0, f1 / T, f2 / T ** 2, f3 / T ** 3

    def state(self, t: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Offset, velocity, acceleration and jerk this unit adds at time t."""
        f0, f1, f2, f3 = self.shape(t)
        d = self.displacement
        return d * f0, d * f1, d * f2, d * f3

    def turn(self, t: float) -> Tuple[np.ndarray, np.ndarray]:
        """Return the rotation vector and its rate (rad, rad/s) this unit adds at time t."""
        f0, f1, _, _ = self.shape(t)
        return self.rotation * f0, self.rotation * f1


def reach(start: float, duration: float, frm: Sequence[float], to: Sequence[float],
          warp: float = 0.0, label: str = 'reach',
          rotation: Sequence[float] = (0.0, 0.0, 0.0)) -> Unit:
    """Minimum-jerk unit from point frm to point to (a convenience for B1), turning by rotation."""
    return Unit(start, duration, np.asarray(to, float) - np.asarray(frm, float),
                warp=warp, label=label, rotation=np.asarray(rotation, float))
