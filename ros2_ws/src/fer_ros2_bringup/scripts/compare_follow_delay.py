#!/usr/bin/env python3
"""
Relates Follow delay runs (run.json of run_follow_delay.py), e.g. the real FER and MuJoCo.

Prints every condition of every run (median over its steps), then, per condition (amplitude,
speed_scaling) measured on both hardware, real minus MuJoCo and real / MuJoCo per column (runs on
the same hardware and condition averaged). With three or more such conditions whose MuJoCo delays
differ by 10 ms or more it also fits delay_real = a * delay_mujoco + b. --csv writes one row per
step for further analysis.

Run inside the container or on any machine with numpy:
    python3 compare_follow_delay.py ~/data/follow_delay
    python3 compare_follow_delay.py run_a/run.json run_b/run.json --csv steps.csv
"""
import argparse
import csv
import json
import os

import numpy as np

COLUMNS = ('follow', 'jtc', 'arm', 'delay', 'tcp_1mm', 'tcp_50', 'past_mm')
FIT_MIN_CONDITIONS = 3
FIT_MIN_SPREAD = 0.01  # s, a fit over closer MuJoCo delays only fits noise


def find_runs(paths):
    files = []
    for path in paths:
        if os.path.isdir(path):
            for root, _, names in os.walk(path):
                files += [os.path.join(root, n) for n in names if n == 'run.json']
        else:
            files.append(path)
    return sorted(files)


def load(files):
    """One record per condition with its run's setup, its median and its steps."""
    rows = []
    for path in files:
        with open(path) as f:
            run = json.load(f)
        name = os.path.basename(os.path.dirname(os.path.abspath(path)))
        params = run.get('motion_server', {})
        for c in run.get('conditions', []):
            a = c.get('analysis')
            if not a:
                continue
            rows.append({'run': name, 'hardware': run['hardware'], 'profile': run.get('profile'),
                         'stop_delay': params.get('follow_stop_delay'),
                         'tcp_source': params.get('follow_tcp_source'),
                         'amplitude': c['amplitude'], 'speed_scaling': c['speed_scaling'],
                         'outcome': (c.get('outcome') or {}).get('code'),
                         'median': a['median'], 'steps': a['steps']})
    return rows


def cell(v, width=8):
    return f'{"-":>{width}}' if v is None or np.isnan(v) else f'{v:{width}.3f}'


def ratio(a, b):
    return a / b if abs(b) > 1e-9 else np.nan


def mean(rows, column):
    values = [r['median'][column] for r in rows if r['median'][column] is not None]
    return float(np.mean(values)) if values else np.nan


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('paths', nargs='+', help='run.json files or folders holding them')
    parser.add_argument('--csv', help='write every step as a row to this file')
    args = parser.parse_args()

    rows = load(find_runs(args.paths))
    if not rows:
        raise SystemExit('no analysed conditions found')

    print('Every condition (median over its steps; s, past in mm)')
    head = f'{"run":<28} {"hw":<6} {"profile":<12} {"ampl":>5} {"speed":>5} '
    print(head + ' '.join(f'{c:>8}' for c in COLUMNS))
    for r in rows:
        print(f'{r["run"][:28]:<28} {r["hardware"]:<6} {str(r["profile"])[:12]:<12} '
              f'{r["amplitude"]:5.3f} {r["speed_scaling"]:5.2f} '
              + ' '.join(cell(r['median'][c]) for c in COLUMNS))

    keys = sorted({(r['amplitude'], r['speed_scaling']) for r in rows})
    pairs = []
    for key in keys:
        same = [r for r in rows if (r['amplitude'], r['speed_scaling']) == key]
        real = [r for r in same if r['hardware'] == 'real']
        sim = [r for r in same if r['hardware'] == 'mujoco']
        if real and sim:
            pairs.append((key, {c: mean(real, c) for c in COLUMNS},
                          {c: mean(sim, c) for c in COLUMNS}))
    if not pairs:
        print('\nNo condition measured on both real and mujoco: nothing to relate yet.')
    else:
        print('\nReal vs MuJoCo per condition (amplitude m, speed_scaling)')
        print(f'{"condition":<14} {"":<10}' + ' '.join(f'{c:>8}' for c in COLUMNS))
        for key, real, sim in pairs:
            label = f'{key[0]:.3f} {key[1]:.2f}'
            for name, values in (('real', real), ('mujoco', sim),
                                 ('real-mjc', {c: real[c] - sim[c] for c in COLUMNS}),
                                 ('real/mjc', {c: ratio(real[c], sim[c]) for c in COLUMNS})):
                print(f'{label:<14} {name:<10}' + ' '.join(cell(values[c]) for c in COLUMNS))
                label = ''
        d_real = np.array([p[1]['delay'] for p in pairs])
        d_sim = np.array([p[2]['delay'] for p in pairs])
        ok = ~(np.isnan(d_real) | np.isnan(d_sim))
        if ok.any():
            print(f'\ndelay: real - mujoco median {np.median(d_real[ok] - d_sim[ok]):.3f} s, '
                  f'real / mujoco median {np.median(d_real[ok] / d_sim[ok]):.2f} '
                  f'over {ok.sum()} condition(s)')
        if ok.sum() >= FIT_MIN_CONDITIONS and np.ptp(d_sim[ok]) >= FIT_MIN_SPREAD:
            a, b = np.polyfit(d_sim[ok], d_real[ok], 1)
            r = np.corrcoef(d_sim[ok], d_real[ok])[0, 1]
            print(f'fit: delay_real = {a:.2f} * delay_mujoco + {b:.3f} s (r = {r:.2f}, '
                  f'{ok.sum()} conditions)')
        else:
            print(f'no fit: it needs >= {FIT_MIN_CONDITIONS} conditions whose MuJoCo delays '
                  f'spread >= {FIT_MIN_SPREAD * 1e3:.0f} ms (vary amplitude and speed_scaling)')

    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['run', 'hardware', 'profile', 'stop_delay', 'tcp_source', 'amplitude',
                        'speed_scaling', 'step', *COLUMNS])
            for r in rows:
                for n, step in enumerate(r['steps'], 1):
                    w.writerow([r['run'], r['hardware'], r['profile'], r['stop_delay'],
                                r['tcp_source'], r['amplitude'], r['speed_scaling'], n,
                                *['' if v is None else v for v in step]])
        print(f'\nsteps written to {args.csv}')


if __name__ == '__main__':
    main()
