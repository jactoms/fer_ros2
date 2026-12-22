#!/usr/bin/env python3
"""
Reaction delay of Follow from a bag of a step run (run_follow_delay.py).

Per step of the target, all on the messages' own stamps (wall time on the robot, the simulation's
clock in MuJoCo):
  follow  target step -> first motion of Follow's joint command (Follow, Servo, Ruckig)
  jtc     command -> first motion of the trajectory controller's reference
  arm     reference -> joint feedback: the time shift that best lines the feedback up with the
          reference (the offset before the step removed): how late the arm carries out its command
  delay   target step -> first reference motion + arm: what follow_stop_delay stands for (tracker
          to joint motion). It does not depend on the command's stamps.
and, for comparison, when the TCP (/motion/tcp_pose) has moved 1 mm and 50 % of the step, and how
far it ran past the step. Onsets are the first sample whose velocity exceeds the noise before the
step: at most one sample late (command 10 ms, controller 1 ms), a little more with a slow
jerk-limited start.

run_follow_delay.py calls analyze() on every bag it records. By hand, inside the container (ROS
sourced):
    python3 analyze_follow_delay.py <run folder>/bag_1
"""
import argparse
import warnings

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

TARGET = '/delay_target'
COMMAND = '/effort_trajectory_controller/joint_trajectory'
STATE = '/effort_trajectory_controller/controller_state'
TCP = '/motion/tcp_pose'
TOPICS = (TARGET, COMMAND, STATE, TCP)
COLUMNS = ('follow', 'jtc', 'arm', 'delay', 'tcp_1mm', 'tcp_50', 'past_mm')
STEP_MIN = 1e-4  # m, a larger change of the target is a step
NOISE_WINDOW = 0.5  # s before a step: its largest velocity sets the onset threshold
NOISE_FACTOR = 3.0
MIN_RATE = 1e-3  # rad/s, the onset threshold is at least this
MAX_LAG = 0.4  # s, largest arm lag searched
FIT_SPAN = 1.5  # s after a step used for the arm lag and the TCP


def seconds(t):
    return t.sec + t.nanosec * 1e-9


def read_bag(uri, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = [t for t in topics if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    classes = {t: get_message(types[t]) for t in present}
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, data, t_recv = reader.read_next()
        out[topic].append((deserialize_message(data, classes[topic]), t_recv * 1e-9))
    return out, sorted(types)


def series(rows):
    """Sorted (t, values) with one sample per stamp (the last received)."""
    if not rows:
        return np.empty(0), np.empty((0, 0))
    t = np.array([r[0] for r in rows])
    v = np.array([r[1] for r in rows], float)
    order = np.argsort(t, kind='stable')
    t, v = t[order], v[order]
    keep = np.append(np.diff(t) > 0.0, True)
    return t[keep], v[keep]


def target_series(msgs):
    return series([(seconds(m.header.stamp), (m.pose.pose.position.x, m.pose.pose.position.y,
                                              m.pose.pose.position.z)) for m, _ in msgs])


def command_series(msgs, notes):
    """Newest point of each joint command at its own time (header stamp + time_from_start)."""
    rows, zero = [], 0
    for m, t_recv in msgs:
        if not m.points:
            continue
        base = seconds(m.header.stamp)
        if base == 0.0:  # 'start now': only the receive time is left
            zero += 1
            base = t_recv
        rows.append((base + seconds(m.points[-1].time_from_start), list(m.points[-1].positions)))
    if zero:
        notes.append(f'{zero} joint commands stamped 0, timed by their receive time')
    return series(rows)


def state_series(msgs):
    t = [seconds(m.header.stamp) for m, _ in msgs]
    t_s, ref = series([(s, list(m.reference.positions)) for s, (m, _) in zip(t, msgs)])
    _, fb = series([(s, list(m.feedback.positions)) for s, (m, _) in zip(t, msgs)])
    return t_s, ref, fb


def tcp_series(msgs):
    return series([(seconds(m.header.stamp),
                    (m.pose.position.x, m.pose.position.y, m.pose.position.z)) for m, _ in msgs])


def covers(t, t0):
    return t.size > 1 and t[0] <= t0 <= t[-1]


def onset(t, q, t0, t_end):
    """First time after t0 the velocity norm of q exceeds the noise before t0."""
    if not covers(t, t0):
        return np.nan
    v = np.linalg.norm(np.diff(q, axis=0), axis=1) / np.diff(t)
    te = t[1:]  # a velocity belongs to the sample that shows the change
    pre = (te >= t0 - NOISE_WINDOW) & (te < t0)
    threshold = max(NOISE_FACTOR * v[pre].max() if pre.any() else 0.0, MIN_RATE)
    hit = np.flatnonzero((te >= t0) & (te < t_end) & (v > threshold))
    return te[hit[0]] if hit.size else np.nan


def arm_lag(t, ref, fb, t0, t_end):
    """Time shift of the feedback behind the reference over [t0, t_end]; nan if unclear."""
    if not covers(t, t0):
        return np.nan
    pre = (t >= t0 - 0.3) & (t < t0)
    win = (t >= t0) & (t <= t_end)
    if pre.sum() < 5 or win.sum() < 50:
        return np.nan
    bias = (fb[pre] - ref[pre]).mean(axis=0)
    span = np.ptp(ref[win], axis=0)
    if span.max() < 1e-4:
        return np.nan
    joints = np.flatnonzero(span >= 0.2 * span.max())
    tw = t[win]
    measured = (fb[win] - bias)[:, joints] / span[joints]
    lags = np.arange(0.0, MAX_LAG + 1e-9, 0.001)
    cost = [np.mean((measured - np.column_stack(
        [np.interp(tw - lag, t, ref[:, j]) for j in joints]) / span[joints]) ** 2)
        for lag in lags]
    best = int(np.argmin(cost))
    return np.nan if best == len(lags) - 1 else float(lags[best])


def tcp_motion(t, p, t0, t_end, direction, amplitude):
    """Return the times to 1 mm and 50 % of the step along it, and the run past it (m)."""
    if not covers(t, t0):
        return np.nan, np.nan, np.nan
    s = (p - p[np.searchsorted(t, t0)]) @ direction
    win = (t >= t0) & (t <= t_end)

    def first(level):
        hit = np.flatnonzero(win & (s >= level))
        return t[hit[0]] - t0 if hit.size else np.nan

    return first(0.001), first(0.5 * amplitude), max(s[win].max() - amplitude, 0.0)


def _nan_to_none(values):
    return [None if np.isnan(v) else round(float(v), 6) for v in values]


def analyze(bag, target=TARGET, command=COMMAND, state=STATE, tcp=TCP):
    """Return the per-step delays of a bag (see the module doc) and their medians."""
    notes = []
    msgs, available = read_bag(bag, [target, command, state, tcp])
    if not msgs[target]:
        raise RuntimeError(f'no {target} in {bag}, topics: {available}')
    t_tg, p_tg = target_series(msgs[target])
    if t_tg[0] == 0.0:
        raise RuntimeError(f'{target} is stamped 0: the target must carry its time')
    t_cmd, q_cmd = command_series(msgs[command], notes)
    t_st, ref, fb = state_series(msgs[state])
    t_tcp, p_tcp = tcp_series(msgs[tcp])
    for name, t in ((command, t_cmd), (state, t_st), (tcp, t_tcp)):
        if t.size == 0:
            notes.append(f'no {name} in the bag: its columns stay empty')
        elif t[-1] < t_tg[0] or t[0] > t_tg[-1]:
            notes.append(f"{name} stamps do not overlap the target's: two clocks (use_sim_time?)")

    jumps = np.linalg.norm(np.diff(p_tg, axis=0), axis=1)
    steps = np.flatnonzero(jumps > STEP_MIN) + 1
    rows = []
    for i in steps:
        t0 = t_tg[i]
        later = t_tg[steps[steps > i]]
        t_end = min(t0 + FIT_SPAN, later[0] - 0.05 if later.size else np.inf)
        step = p_tg[i] - p_tg[i - 1]
        amplitude = float(np.linalg.norm(step))
        t_c = onset(t_cmd, q_cmd, t0, t_end)
        t_r = onset(t_st, ref, t0, t_end)
        lag = arm_lag(t_st, ref, fb, t0, t_end)
        one_mm, half, past = tcp_motion(t_tcp, p_tcp, t0, t_end, step / amplitude, amplitude)
        rows.append([t_c - t0, t_r - t_c, lag, t_r - t0 + lag, one_mm, half, past * 1e3])
    table = np.array(rows, float).reshape(-1, len(COLUMNS))
    with warnings.catch_warnings():  # a column of nan only (e.g. no TCP topic) stays nan
        warnings.simplefilter('ignore', RuntimeWarning)
        median = np.nanmedian(table, axis=0) if len(table) else np.full(len(COLUMNS), np.nan)
    return {'bag': bag, 'columns': list(COLUMNS), 'notes': notes,
            'steps': [_nan_to_none(r) for r in table],
            'median': dict(zip(COLUMNS, _nan_to_none(median)))}


def print_report(result):
    for note in result['notes']:
        print(f'note: {note}')
    print(f"{len(result['steps'])} steps in {result['bag']}   (s; past in mm)")
    print('    step ' + ' '.join(f'{c:>8}' for c in result['columns']))

    def cells(values):
        return ' '.join(f'{"-":>8}' if v is None else f'{v:8.3f}' for v in values)

    for n, row in enumerate(result['steps'], 1):
        print(f'{n:8d} ' + cells(row))
    print('  median ' + cells([result['median'][c] for c in result['columns']]))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('bag', help='bag directory')
    parser.add_argument('--target', default=TARGET)
    parser.add_argument('--command', default=COMMAND)
    parser.add_argument('--state', default=STATE)
    parser.add_argument('--tcp', default=TCP)
    args = parser.parse_args()
    try:
        result = analyze(args.bag, args.target, args.command, args.state, args.tcp)
    except RuntimeError as e:
        raise SystemExit(str(e))
    print_report(result)


if __name__ == '__main__':
    main()
