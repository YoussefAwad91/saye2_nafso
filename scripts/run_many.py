#!/usr/bin/env python3
"""Several seeds, one simulation at a time, then one table and one plot per question.

Usage: run_many.py OUTPUT_FOLDER [--tasks 2] [--noise false true sensors harsh] [--seeds 21 22 23 24 25]
                   [--floor plain|corridor] [--extra-params FILE] [--plots-only]
Finished runs are kept, so running the same line again carries on where it stopped.
It refuses a folder whose runs used other settings or other code.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
from matplotlib.figure import Figure

from evaluate_simulation import source_hashes
import run_plots as plots
from run_control import close_run, other_simulators
from run_data import ROOT

NAMES = [('false', 'Clean'), ('true', 'Normal'), ('sensors', 'New noise'), ('harsh', 'Harsh')]
QUESTIONS = {   # file name: result key, scale, axis label, reference line
    'lane_error': ('lane_centre_error_worst_m', 100, 'Worst distance from lane centre (cm)', None),
    'box_gap': ('closest_gap_to_box_m', 100, 'Closest gap to a box (cm)', (0, 'touching')),
    'finish_time': ('finish_time_s', 1, 'Finish time (s)', None),
    'inside_ellipse': ('inside_2sigma_percent', 1, 'Truth inside the orange oval (% of the time)', (plots.IDEAL_INSIDE, 'about 86% is right')),
    'forward_error': ('final_forward_error_m', 100, 'Forward position error at the end (cm)', (0, None))}


def same_run(summary, extra, floor='plain'):
    """True when a finished run used these settings and this code."""
    return (summary.get('extra_params_contents') == (extra.read_text() if extra else None)
            and summary.get('floor', 'plain') == floor
            and summary.get('source_hashes') == source_hashes())


def run_one(folder, task, noise, seed, extra, floor='plain'):
    summary = folder / f'task{task}-{noise}-{seed}-summary.json'
    if summary.exists():
        saved = json.loads(summary.read_text())
        if saved['reason'] != 'interrupted':
            if not same_run(saved, extra, floor):
                sys.exit(f'{folder} holds a run with other settings or other code. Choose a new output folder.')
            return
    while other_simulators():
        print('Another simulation is open; waiting for it to finish', flush=True)
        time.sleep(15)
    partition = f'batch_{os.getpid()}_{int(time.time())}'
    env = dict(os.environ, GZ_PARTITION=partition, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '93'))
    command = [sys.executable, str(ROOT / 'scripts/evaluate_simulation.py'), '--task', str(task), '--noisy', noise,
               '--seed', str(seed), '--output', str(folder), '--floor', floor] + (['--extra-params', str(extra)] if extra else [])
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / 'batch.log').open('w') as log:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            process.wait()
        except KeyboardInterrupt:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=30)
            raise
        finally:
            close_run(partition)


def collect(out):
    rows = []
    for samples in sorted(out.glob('task*/*-samples.jsonl')):
        if samples.with_name(samples.name.replace('-samples.jsonl', '-summary.json')).exists():
            result = plots.analyse(samples)[2]
            rows.append(dict(folder=samples.parent.name, level=samples.name.split('-')[1], result=plots.headline(result), **result))
    if rows:
        keys = list(dict.fromkeys(k for r in rows for k in r))
        with (out / 'all_runs.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, keys)
            writer.writeheader()
            writer.writerows(rows)
        (out / 'all_runs.json').write_text(json.dumps(rows, indent=1))
    return rows


def _axes(title_note):
    fig = Figure(figsize=(8, 4.6), layout='constrained')
    ax = fig.add_subplot()
    ax.grid(axis='y', color='#ddd8cb', lw=.8)
    ax.set_axisbelow(True)
    ax.set_title(title_note, fontsize=11, color=plots.GREY)
    return fig, ax


def draw(rows, out):
    for task in sorted({r['task'] for r in rows}):
        mine = [r for r in rows if r['task'] == task]
        levels = [(k, n) for k, n in NAMES if any(r['level'] == k for r in mine)]
        groups = [[r for r in mine if r['level'] == k] for k, _ in levels]
        labels = [f'{n}\n{len(g)} runs' for (_, n), g in zip(levels, groups)]
        note = f"Task {task}, {len(mine)} runs in total"
        folder = out / 'plots'
        folder.mkdir(exist_ok=True)

        fig, ax = _axes(note)
        passed = [sum(bool(r.get('passed')) for r in g) for g in groups]
        ax.bar(labels, [100 * p / len(g) for p, g in zip(passed, groups)], width=.5, color=plots.FILTER)
        for i, (p, g) in enumerate(zip(passed, groups)):
            ax.annotate(f'{p} of {len(g)}', (i, 100 * p / len(g)), (0, 5), textcoords='offset points', ha='center')
        ax.set_ylim(0, 112)
        ax.set_ylabel('Runs passed (%)')
        _save(fig, folder / f'task{task}_pass_rate')

        for name, (key, scale, label, line) in QUESTIONS.items():
            data = [[scale * r[key] for r in g if r.get(key) is not None] for g in groups]
            if not any(data):
                continue
            missing = sum(len(g) - len(d) for g, d in zip(groups, data))
            fig, ax = _axes(note + (f', {missing} without a value' if missing else ''))
            ax.boxplot(data, widths=.4, showfliers=False, medianprops=dict(color=plots.INK, lw=2), boxprops=dict(color=plots.GREY),
                       whiskerprops=dict(color=plots.GREY), capprops=dict(color=plots.GREY))
            for i, values in enumerate(data, 1):       # every run is drawn, a box alone hides how few there are
                spread = np.linspace(-.1, .1, len(values)) if len(values) > 1 else np.zeros(len(values))
                ax.plot(i + spread, values, 'o', ms=7, color=plots.FILTER, alpha=.75, mec='white')
            if line:
                ax.axhline(line[0], color=plots.INK, lw=1.2, ls='--')
                if line[1]:
                    ax.annotate(line[1], (1, line[0]), (-2, 4), xycoords=('axes fraction', 'data'), textcoords='offset points', ha='right')
            ax.set_xticks(range(1, len(labels) + 1), labels)
            ax.set_ylabel(label)
            _save(fig, folder / f'task{task}_{name}')


def _save(fig, path):
    fig.savefig(path.with_suffix('.png'), dpi=200)
    fig.savefig(path.with_suffix('.pdf'))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('output', type=Path)
    parser.add_argument('--tasks', type=int, nargs='+', default=[2])
    parser.add_argument('--noise', nargs='+', choices=[k for k, _ in NAMES], default=['false', 'true', 'harsh'])
    parser.add_argument('--seeds', type=int, nargs='+', default=[21, 22, 23, 24, 25])
    parser.add_argument('--floor', choices=['plain', 'corridor'], default='plain')
    parser.add_argument('--extra-params', type=Path)
    parser.add_argument('--plots-only', action='store_true')
    args = parser.parse_args()
    if not args.plots_only:
        jobs = [(t, n, s) for s in args.seeds for t in args.tasks for n in args.noise]   # seed first: even groups if cut short
        for i, (task, noise, seed) in enumerate(jobs, 1):
            print(f'{i} of {len(jobs)}: task {task}, {noise}, seed {seed}', flush=True)
            run_one(args.output / f'task{task}_{noise}_{seed}', task, noise, seed, args.extra_params, args.floor)
    rows = collect(args.output)
    draw(rows, args.output)
    for r in rows:
        print(f"{r['folder']}: {r['result']}")


if __name__ == '__main__':
    main()
