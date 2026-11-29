"""
Command-line tools for the hand scenarios.

  hand_scenario_lint [scenario ...] [--seeds N]
      per scenario over N seeds: draw attempts, length, peak speed / acceleration / jerk,
      physical; all shipped scenarios when none is given
  hand_scenario_plot <scenario> [--seed S] [--out file.png]
      position and speed over time with the events (matplotlib; run it in the container)
"""
from __future__ import annotations

import argparse
import sys
from typing import List, Optional

from fer_hand_mjc.scenario.loader import load, load_regions, resolve, scenario_dir
import numpy as np


def _profile(source, dt: float = 0.002):
    ts = np.arange(-0.2, source.end_time + 0.5, dt)
    states = [source.sample(t) for t in ts]
    return ts, states


def lint_main(argv: Optional[List[str]] = None) -> int:
    """Print the kinematics of each scenario over several seeds."""
    parser = argparse.ArgumentParser(description='Check hand scenarios over several seeds.')
    parser.add_argument('scenarios', nargs='*', help='names or paths (default: all shipped)')
    parser.add_argument('--seeds', type=int, default=20)
    args = parser.parse_args(argv)
    names = args.scenarios or sorted(p.stem for p in scenario_dir().glob('[NPS]*.yaml'))
    regions = load_regions()
    print(f"{'scenario':22s} {'class':5s} {'attempts':>8s} {'length s':>11s} "
          f"{'peak v m/s':>11s} {'peak a m/s2':>12s} {'peak j m/s3':>12s} physical")
    for name in names:
        spec = load(name)
        rows = []
        for seed in range(args.seeds):
            r = resolve(spec, seed, regions)
            source = r.source()
            _, states = _profile(source)
            rows.append((r.attempt, source.end_time,
                         max(np.linalg.norm(s.velocity) for s in states),
                         max(np.linalg.norm(s.acceleration) for s in states),
                         max(np.linalg.norm(s.jerk) for s in states), source.physical))
        a = np.array([row[:5] for row in rows])

        def span(col, fmt):
            return f'{a[:, col].min():{fmt}}-{a[:, col].max():{fmt}}'

        print(f"{spec['name']:22s} {spec['class']:5s} {int(a[:, 0].max()):8d} "
              f"{span(1, '.1f'):>11s} {span(2, '.2f'):>11s} {span(3, '.1f'):>12s} "
              f"{span(4, '.0f'):>12s} {all(row[5] for row in rows)}")
    return 0


def plot_main(argv: Optional[List[str]] = None) -> int:
    """Plot one scenario instance."""
    parser = argparse.ArgumentParser(description='Plot a hand scenario.')
    parser.add_argument('scenario')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--out', default='', help='image file (default: <name>_seed<S>.png)')
    args = parser.parse_args(argv)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    r = resolve(args.scenario, args.seed)
    source = r.source()
    ts, states = _profile(source)
    p = np.array([s.position for s in states])
    v = np.array([np.linalg.norm(s.velocity) for s in states])
    fig, (ax_p, ax_v) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    for i, axis in enumerate('xyz'):
        ax_p.plot(ts, p[:, i], label=axis)
    ax_v.plot(ts, v, color='k')
    for e in r.events:
        label = e['data'].get('name', e['data'].get('type', e['kind']))
        for ax in (ax_p, ax_v):
            ax.axvline(e['t'], color='0.6', lw=0.8, ls='--')
        ax_v.annotate(label, (e['t'], v.max() * 1.02), rotation=90, fontsize=7, va='bottom')
    ax_p.set_ylabel('hand position (m)')
    ax_p.legend(loc='upper right')
    ax_v.set_ylabel('hand speed (m/s)')
    ax_v.set_xlabel('scenario time (s)')
    ax_p.set_title(f'{r.name}, seed {r.seed} (class {r.cls}, attempt {r.attempt})')
    fig.tight_layout()
    out = args.out or f'{r.name}_seed{r.seed}.png'
    fig.savefig(out, dpi=120)
    print(out)
    return 0


if __name__ == '__main__':
    sys.exit(lint_main())
