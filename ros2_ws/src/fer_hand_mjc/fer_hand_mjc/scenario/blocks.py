"""
Building blocks of a hand scenario (HAND_SCENARIO_DESIGN.md, section 3).

Each adds units to a timeline.

B1 reach + B2 skew      add_reach (peak_at = fraction of the duration at peak speed)
B3 target change        add_target_change (second unit on top of the first: Flash & Henis 1991)
B4 correction + B5      scatter_error + add_reach(correct=True): the reach aims off by a speed-
   scatter              dependent error (Harris & Wolpert 1998), a corrective unit removes it
                        (Meyer et al. 1988), overlapping as in Lee et al. 1997
B7 drift                add_drift: chain of small overlapping units (turn=True: of the
                        orientation)
O  turn                 add_reach(rotation=...): the hand turns during the reach (transport and
                        hand orientation are coupled: Desmurget et al. 1996); add_turn: a turn
                        while presenting (same minimum-jerk unit, rotation only; an
                        approximation for rotations, Salmond et al. 2017)
S  jump                 add_jump: non-physical step (stress scenarios only), of the position
                        and/or the orientation
"""
from __future__ import annotations

from typing import Optional, Sequence, Tuple

from fer_hand_mjc.scenario.region import Box
from fer_hand_mjc.scenario.timeline import Timeline
from fer_hand_mjc.scenario.units import Unit, warp_for_peak
import numpy as np

# Lee et al. 1997 (full text, Table 1 and Discussion; 6 subjects, 2862 sub-movements): "the onset
# of a submovement preceded the offset of the preceding submovement by 0.25 s" (inter-submovement
# interval -0.252 +- 0.168 s); sub-movement frequency 2.49 +- 0.60 Hz; duration 0.561 +- 0.205 s.
# CORRECTION_DURATION = 0.65 s lies within one SD of the measured 0.56 s and is kept, so every
# scenario draws the same motion as before. Lee measured the interception of slowly moving
# targets: using it for the end correction of a static reach is an analogy.
CORRECTION_LEAD = 0.25
CORRECTION_DURATION = 0.4 + CORRECTION_LEAD


def scatter_error(rng: np.random.Generator, coefficient: float, distance: float,
                  duration: float) -> np.ndarray:
    """End-point error of a reach: isotropic normal, sd = coefficient * peak speed (m)."""
    if coefficient < 0.0 or duration <= 0.0:
        raise ValueError('scatter coefficient must be >= 0 and duration > 0')
    sd = coefficient * 1.875 * distance / duration
    return rng.normal(0.0, sd, size=3) if sd > 0.0 else np.zeros(3)


def add_reach(tl: Timeline, start: float, frm: Sequence[float], to: Sequence[float],
              duration: float, peak_at: float = 0.5, error: Optional[Sequence[float]] = None,
              correct: bool = True, label: str = 'reach',
              rotation: Sequence[float] = (0.0, 0.0, 0.0)) -> Unit:
    """
    Minimum-jerk reach frm -> to, starting at start; returns the main unit.

    With an error, the main unit ends at to + error; with correct, a corrective unit (-error)
    starts CORRECTION_LEAD before the main unit ends, so the hand settles at to. rotation: the
    hand turns by it during the main unit (no scatter, no correction of the turn).
    """
    frm = np.asarray(frm, float)
    to = np.asarray(to, float)
    err = np.zeros(3) if error is None else np.asarray(error, float)
    warp = 0.0 if abs(peak_at - 0.5) < 1e-12 else warp_for_peak(peak_at)
    main = tl.add(Unit(start, duration, to + err - frm, warp=warp, label=label,
                       rotation=np.asarray(rotation, float)))
    if correct and np.any(err != 0.0):
        tl.add(Unit(start + duration - CORRECTION_LEAD, CORRECTION_DURATION, -err,
                    label='correction'))
    return main


def add_target_change(tl: Timeline, start: float, old: Sequence[float], new: Sequence[float],
                      duration: float) -> Unit:
    """Second unit old -> new on top of the running reach (superposition)."""
    return tl.add(Unit(start, duration, np.asarray(new, float) - np.asarray(old, float),
                       label='target change'))


def add_drift(tl: Timeline, rng: np.random.Generator, start: float, duration: float,
              speed: float, origin: Sequence[float], box: Box,
              unit_duration: Tuple[float, float] = (1.0, 2.0), turn: bool = False) -> np.ndarray:
    """
    Slow drift: overlapping units in random directions from start for duration.

    Each unit lasts unit_duration (uniform, shortened at the end but never below its minimum)
    and moves speed * its duration (so speed is each unit's average speed); the next starts
    halfway through it. A step that would leave the box
    (around origin + the drift so far) is reflected, or skipped if that leaves it too. Returns
    the net drift (the hand ends at origin + it).

    turn: drift of the orientation instead: speed in rad/s, origin and box are rotation vectors
    (rad), the units only turn the hand.
    """
    if speed < 0.0 or duration < 0.0:
        raise ValueError('drift speed and duration must be >= 0')
    lo, hi = unit_duration
    if not 0.0 < lo <= hi:
        raise ValueError('drift unit_duration needs 0 < min <= max')
    origin = np.asarray(origin, float)
    net = np.zeros(3)
    if speed == 0.0:
        return net
    t, end = start, start + duration
    while end - t >= lo:  # every unit lasts at least lo: no short, jerky tail unit
        T = min(float(rng.uniform(lo, hi)), end - t)
        direction = rng.normal(size=3)
        step = speed * T * direction / np.linalg.norm(direction)
        if not box.contains(origin + net + step):
            step = -step
            if not box.contains(origin + net + step):
                t += T / 2.0
                continue
        if turn:
            tl.add(Unit(t, T, np.zeros(3), rotation=step, label='turn drift'))
        else:
            tl.add(Unit(t, T, step, label='drift'))
        net += step
        t += T / 2.0
    return net


def add_turn(tl: Timeline, start: float, rotation: Sequence[float], duration: float,
             peak_at: float = 0.5, label: str = 'turn') -> Unit:
    """
    Minimum-jerk turn of the hand by rotation (rad, world frame), the position kept.

    The minimum-jerk shape is an approximation for rotations: its evidence is for hand position
    (Flash & Hogan 1985); wrist rotations are measurably less smooth (Salmond et al. 2017).
    """
    warp = 0.0 if abs(peak_at - 0.5) < 1e-12 else warp_for_peak(peak_at)
    return tl.add(Unit(start, duration, np.zeros(3), warp=warp, label=label,
                       rotation=np.asarray(rotation, float)))


def add_jump(tl: Timeline, t: float, offset: Sequence[float],
             rotation: Sequence[float] = (0.0, 0.0, 0.0)) -> Unit:
    """Instant step of the hand by offset and rotation at t: not physical, stress only."""
    return tl.add(Unit(t, 0.0, offset, physical=False, label='jump',
                       rotation=np.asarray(rotation, float)))
