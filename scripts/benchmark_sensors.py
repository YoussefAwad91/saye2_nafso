#!/usr/bin/env python3
"""Compare the sensors alone, together, and with and without the filter, on the same recorded runs.

Usage: benchmark_sensors.py OUTPUT_FOLDER BATCH_FOLDER [BATCH_FOLDER ...]

It replays finished runs (folders made by run_many.py) through every method. Nothing drives the car, and
the true position is only used to score. Every method starts from the known start position, and the gyro
and accelerometer offsets are measured while the car stands still, as the car does.

"Trust the IMU more" gives each sensor its own error size, which is what the car's filter does with the gyro.
"Trust the encoder more" swaps the two sizes. Nothing here was tuned to make a method win.
"""
import csv
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np
from matplotlib.figure import Figure

from run_data import ROOT, RunData, at, robot_config, step_values
import run_plots as plots

sys.path.insert(0, str(ROOT / 'src/localization'))
from localization.planar_filter import PlanarFilter  # noqa: E402

STILL = 50                      # gyro readings used for the offset, as in localization_node.py
CPR = 453.2                     # wheel counts per turn, sim_params.yaml
LANE = .4                       # m
LOOKAHEAD = .54                 # m ahead of the axle where the camera measures the lane offset
CAMERA_HEADING, CAMERA_SIDE = math.radians(1.), .02     # told error of one camera reading: a camera fitted 1 degree off
JUMP_HEADING, JUMP_SIDE = math.radians(5.), .08         # a reading further off than this is ignored
OFFSETS = (0., .003, .01, .03)  # rad/s added to the gyro, to see what a bad offset does
ACCEL_NOISE = .028              # m/s2, MPU-6050 datasheet
LEVELS = {'true': 'Normal', 'sensors': 'New noise', 'false': 'Clean', 'harsh': 'Harsh'}


class Recording(RunData):
    """A saved run that also keeps the forward accelerometer."""

    def __init__(self, task=2):
        super().__init__(task)
        self.imu = []

    def feed(self, topic, m):
        super().feed(topic, m)
        if topic == 'imu/data':
            self.imu.append((self.gyro[-1][0], m['angular_velocity']['z'], m['linear_acceleration']['x']))


class Run:
    """The sensor readings of one run as arrays, and the truth to score with."""

    def __init__(self, samples, cfg):
        data = Recording.load(samples)
        self.name, self.task = samples.parent.name, data.task
        parts = samples.name.replace('-samples.jsonl', '').split('-')
        self.level, self.seed = parts[1], int(parts[2])
        self.radius, self.track = cfg['radius'], cfg['track']
        self.start = (.15, -.2 if self.task == 2 else 0., 0.)
        wheels, imu = np.array(data.wheels), np.array(data.imu)
        self.t = wheels[:, 0]
        self.dt = np.diff(self.t, prepend=self.t[0] - .02)
        self.speed = self.radius * (wheels[:, 1] + wheels[:, 2]) / 2
        self.wheel_turn = self.radius * (wheels[:, 2] - wheels[:, 1]) / self.track
        self.imu_t = imu[STILL:, 0]
        self.gyro = imu[STILL:, 1] - imu[:STILL, 1].mean()
        self.accel = imu[STILL:, 2] - imu[:STILL, 2].mean()
        self.imu_dt = np.diff(self.imu_t, prepend=self.imu_t[0])
        lane = np.array([r for r in data.lane if r[1]], dtype=float)
        self.camera = lane[:, [0, 2, 3]]        # time, offset, heading error
        truth = np.array(data.truth)
        truth = truth[np.concatenate([[True], np.diff(truth[:, 0]) > 0])]
        yaw = np.unwrap(truth[:, 3])
        dx, dy = np.diff(truth[:, 1], prepend=truth[0, 1]), np.diff(truth[:, 2], prepend=truth[0, 2])
        travelled = np.cumsum(dx * np.cos(yaw) + dy * np.sin(yaw))
        self.truth = dict(t=truth[:, 0], x=truth[:, 1], y=truth[:, 2], yaw=yaw, travelled=travelled)
        moving = np.flatnonzero(travelled > .01)
        inside = (self.t >= truth[moving[0], 0]) & (self.t <= truth[-1, 0]) & (self.t >= self.imu_t[0])
        self.score_at = self.t[inside]           # the same moments for every method
        self.changing = step_values(self.score_at, data.changing, 0) == 1
        estimate = np.array(data.estimate)
        self.live = estimate[:, [0, 1, 2, 3]]    # what the car's own program said during the run
        step = 2 * math.pi * self.radius / CPR
        self.step_var = step ** 2 / 6            # rounding error of the difference between two wheel positions

    def error(self, t, value, key):
        """Method minus truth at the scoring moments. A method that is not continuous holds its last value."""
        index = np.clip(np.searchsorted(t, self.score_at, side='right') - 1, 0, None)
        return np.asarray(value)[index] - np.interp(self.score_at, self.truth['t'], self.truth[key])


# ---------------------------------------------------------------- experiment 1: encoder and IMU

def distance(run, method):
    """(time, metres travelled)"""
    if method == 'Encoder alone':
        return run.t, np.cumsum(run.speed * run.dt)
    if method == 'IMU alone':
        return run.imu_t, np.cumsum(np.cumsum(run.accel * run.imu_dt) * run.imu_dt)
    wheel_var = np.median(run.step_var / (2 * run.dt ** 2)) + .005 ** 2
    per_step = 2 * (ACCEL_NOISE * .01) ** 2         # speed error the accelerometer adds between two wheel readings
    if method == 'Both, trust encoder more':
        wheel_var, per_step = per_step, wheel_var
    speed, var, out, i, last = 0., 1e-4, [], 0, run.t[0]
    travelled = 0.
    for t, measured in zip(run.t, run.speed):
        while i < len(run.imu_t) and run.imu_t[i] <= t:
            speed += run.accel[i] * run.imu_dt[i]
            i += 1
        var += per_step
        gain = var / (var + wheel_var)
        speed += gain * (measured - speed)
        var *= 1 - gain
        travelled += speed * (t - last)
        last = t
        out.append(travelled)
    return run.t, np.array(out)


def fuse(run, wheel=None, gyro=None, camera=None, drift=0.):
    """The car's own filter with chosen inputs. wheel and gyro: 'own' error size, 'swapped', or None for unused.

    camera: None, 'all', 'near the estimate' or 'no sudden jumps'. Returns t, x, y, yaw and the camera readings refused.
    """
    f = PlanarFilter(*run.start)
    f.predict_to(run.imu_t[0])
    wheel_var = 2 * run.step_var / (run.track ** 2 * run.dt ** 2) + .01 ** 2
    gyro_var = .0017 ** 2 if run.level == 'sensors' else 1e-6
    events = [(t, 0, i) for i, t in enumerate(run.t) if t > run.imu_t[0]] + [(t, 1, i) for i, t in enumerate(run.imu_t)]
    if camera:
        events += [(r[0], 2, i) for i, r in enumerate(run.camera) if r[0] > run.imu_t[0]]
    out, refused, used = [], [], None
    for t, kind, i in sorted(events):
        if not f.predict_to(t):
            continue
        if kind == 0:
            f.speed = run.speed[i]
            f.speed_var = run.step_var / (2 * run.dt[i] ** 2) + .005 ** 2
            if wheel:
                f.rate_update(run.wheel_turn[i], wheel_var[i] if wheel == 'own' else gyro_var)
        elif kind == 1 and gyro:
            f.rate_update(run.gyro[i] + drift, gyro_var if gyro == 'own' else np.median(wheel_var))
        elif kind == 2:
            heading, side = lane_position(run, run.camera[i], f.state[1])
            off = math.remainder(heading - f.state[2], 2 * math.pi), side - f.state[1]
            if camera != 'all':
                away = off
                if camera == 'no sudden jumps' and used and t - used[0] < 1.:
                    away = off[0] - used[1], off[1] - used[2]        # only what changed since the last good picture
                if abs(away[0]) > JUMP_HEADING or abs(away[1]) > JUMP_SIDE:
                    refused.append(i)
                    continue
            correct(f, 2, off[0], CAMERA_HEADING ** 2)
            correct(f, 1, side - f.state[1], CAMERA_SIDE ** 2)
            used = (t, math.remainder(heading - f.state[2], 2 * math.pi), side - f.state[1])
        out.append((t, *f.state[:3]))
    t, x, y, yaw = np.array(out).T
    return t, x, y, np.unwrap(yaw), refused


def correct(f, state, error, variance):
    """Pull one value of the filter towards a direct reading of it."""
    gain = f.P[:, state] / (f.P[state, state] + variance)
    f.state += gain * error
    f.P = f.P - np.outer(gain, f.P[state, :])


def lane_position(run, reading, near):
    """(heading, sideways position of the axle). The picture shows a lane, not which one: take the lane nearest to `near`."""
    _, offset, heading_error = reading
    side = LOOKAHEAD * math.sin(heading_error) - offset        # from the centre of the lane it sees
    if run.task == 2:
        side += .2 + LANE * round((near - .2 - side) / LANE)
    return -heading_error, side


# ---------------------------------------------------------------- experiment 2: gyro and camera

def camera_alone(run):
    """Heading and sideways position from each picture, held until the next one."""
    near, rows = run.start[1], []
    for reading in run.camera:
        heading, near = lane_position(run, reading, near)
        rows.append((reading[0], near, heading))
    return np.array(rows).T


def without_filter(run, turn_t, turn):
    """Wheel speed, and a heading made by simply adding up a turning speed."""
    yaw = at(run.t, turn_t, np.cumsum(turn * np.diff(turn_t, prepend=turn_t[0])))
    yaw = np.where(np.isfinite(yaw), yaw, 0.)
    x = run.start[0] + np.cumsum(run.speed * run.dt * np.cos(yaw))
    y = run.start[1] + np.cumsum(run.speed * run.dt * np.sin(yaw))
    return run.t, x, y, yaw


def replay(run):
    """Every method on one run: rows of (experiment, quantity, part of the run, method, RMS error, error at the end)."""
    rows = []

    def add(experiment, quantity, method, error, scale):
        error = scale * error
        for part, mask in (('whole run', np.ones(len(error), bool)), ('following a lane', ~run.changing), ('changing lane', run.changing)):
            if mask.any() and (part == 'whole run' or run.task == 2):
                rows.append(dict(run=run.name, level=run.level, task=run.task, seed=run.seed, experiment=experiment, quantity=quantity,
                                 part=part, method=method, rms=float(np.sqrt(np.mean(error[mask] ** 2))),
                                 worst=float(np.abs(error[mask]).max()), end=float(error[-1]) if part == 'whole run' else None))

    degrees = 180 / math.pi
    for method in ('Encoder alone', 'IMU alone', 'Both, trust encoder more', 'Both, trust IMU more'):
        add('encoder and IMU', 'distance (cm)', method, run.error(*distance(run, method), 'travelled'), 100)
    trials = {'Encoder alone': dict(wheel='own'), 'IMU alone': dict(gyro='own'), 'Both, trust encoder more': dict(wheel='swapped', gyro='swapped'),
              'Both, trust IMU more': dict(wheel='own', gyro='own')}
    for method, inputs in trials.items():
        t, _, _, yaw, _ = fuse(run, **inputs)
        add('encoder and IMU', 'heading (deg)', method, run.error(t, yaw, 'yaw'), degrees)

    t, side, heading = camera_alone(run)
    add('gyro and camera', 'heading (deg)', 'Camera alone', run.error(t, heading, 'yaw'), degrees)
    add('gyro and camera', 'sideways (cm)', 'Camera alone', run.error(t, side, 'y'), 100)
    trials = {'Gyro alone': None, 'Both, every picture': 'all', 'Both, ignore pictures far from the estimate': 'near the estimate',
              'Both, ignore sudden jumps': 'no sudden jumps'}
    for drift in OFFSETS:
        for method, camera in trials.items():
            t, _, y, yaw, refused = fuse(run, gyro='own', camera=camera, drift=drift)
            experiment = 'gyro and camera' + (f', gyro {drift} rad/s off' if drift else '')
            add(experiment, 'heading (deg)', method, run.error(t, yaw, 'yaw'), degrees)
            add(experiment, 'sideways (cm)', method, run.error(t, y, 'y'), 100)
            if camera:
                good = good_pictures(run)
                rows.append(dict(run=run.name, level=run.level, task=run.task, seed=run.seed, experiment=experiment, part='whole run', method=method,
                                 quantity='good pictures refused (%)', rms=100 * sum(good[i] for i in refused) / max(1, good.sum()), worst=None, end=None))

    paths = {'No filter: wheel speed + wheel turning': without_filter(run, run.t, run.wheel_turn),
             'No filter: wheel speed + added-up gyro': without_filter(run, run.imu_t, run.gyro),
             'Filter, as the car drives now': fuse(run, wheel='own', gyro='own')[:4],
             'Filter, as recorded in the run': (run.live[:, 0], run.live[:, 1], run.live[:, 2], np.unwrap(run.live[:, 3]))}
    for method, (t, x, y, yaw) in paths.items():
        ex, ey = run.error(t, x, 'x'), run.error(t, y, 'y')
        add('with and without the filter', 'position (cm)', method, np.hypot(ex, ey), 100)
        add('with and without the filter', 'heading (deg)', method, run.error(t, yaw, 'yaw'), degrees)
    return rows


def good_pictures(run):
    """Pictures that were right, by the truth: used only to count how many good ones a rule throws away."""
    yaw = np.interp(run.camera[:, 0], run.truth['t'], run.truth['yaw'])
    return np.abs(-run.camera[:, 2] - yaw) < JUMP_HEADING


# ---------------------------------------------------------------- table and plots

def summary(rows):
    """One line per method: median over runs, and the best and worst run."""
    lines = {}
    for r in rows:
        key = tuple(r[k] for k in ('experiment', 'quantity', 'level', 'part', 'method'))
        lines.setdefault(key, []).append(r['rms'])
    return [dict(zip(('experiment', 'quantity', 'level', 'part', 'method'), key), runs=len(v), median=float(np.median(v)), best=min(v), worst=max(v))
            for key, v in lines.items()]


def draw(rows, out, experiment, quantity, parts):
    """One dot per run, one row per method; both noise levels on the same scale."""
    chosen = [r for r in rows if r['experiment'] == experiment and r['quantity'] == quantity]
    levels = [k for k in LEVELS if any(r['level'] == k for r in chosen)]
    methods = list(dict.fromkeys(r['method'] for r in chosen))
    fig = Figure(figsize=(5.2 * len(parts) + 2.6, .62 * len(methods) * len(levels) + 1.5), layout='constrained')
    axes = np.atleast_1d(fig.subplots(1, len(parts), sharex=True, sharey=True))
    colour = dict(zip(levels, (plots.INK, plots.FILTER, plots.WHEELS, plots.RAW)))
    for ax, part in zip(axes, parts):
        for m, method in enumerate(methods):
            for k, level in enumerate(levels):
                values = sorted(max(r['rms'], 1e-3) for r in chosen if r['method'] == method and r['level'] == level and r['part'] == part)
                if not values:
                    continue
                y = m + .32 * (k - (len(levels) - 1) / 2)
                ax.plot([values[0], values[-1]], [y, y], color=colour[level], lw=1.5, alpha=.4)
                ax.plot(values, [y] * len(values), 'o', ms=6, color=colour[level], alpha=.45, mec='none')
                ax.plot([np.median(values)], [y], '|', ms=17, mew=3, color=colour[level], label=LEVELS[level] if m == 0 else None)
                ax.annotate(f'{np.median(values):.2g}' if np.median(values) < 10 else f'{np.median(values):.0f}', (values[-1], y), (7, 0),
                            textcoords='offset points', va='center', fontsize=10)
        ax.set_xscale('log')
        ax.margins(x=.12)
        ax.grid(axis='x', color='#ddd8cb', lw=.8)
        ax.set_axisbelow(True)
        ax.xaxis.set_major_formatter(lambda v, _: f'{v:g}')
        ax.set_xlabel(f"Error in {quantity.replace(' (', ', ').rstrip(')')} (each step is 10 times more)")
        ax.set_title(part.capitalize() if len(parts) > 1 else '')
    axes[0].set_yticks(range(len(methods)), methods)
    axes[0].invert_yaxis()
    axes[-1].legend(loc='lower right', bbox_to_anchor=(1, 1), ncols=len(levels), borderaxespad=.2, handlelength=.6)
    save(fig, out, f"{experiment} {quantity.split(' (')[0]}")


def draw_offsets(rows, out):
    """What a gyro that is off by a fixed amount does to the heading, with each way of using the camera."""
    chosen = [r for r in rows if r['experiment'].startswith('gyro and camera') and r['quantity'] == 'heading (deg)'
              and r['part'] == 'whole run' and r['method'] != 'Camera alone']
    levels = [k for k in LEVELS if any(r['level'] == k for r in chosen)]
    fig = Figure(figsize=(5.4 * len(levels) + 2.2, 4.8), layout='constrained')
    colours = (plots.INK, plots.FILTER, plots.WHEELS, plots.BOX)
    for ax, level in zip(np.atleast_1d(fig.subplots(1, len(levels), sharey=True)), levels):
        for (method, colour) in zip(dict.fromkeys(r['method'] for r in chosen), colours):
            groups = [[r['rms'] for r in chosen if r['level'] == level and r['method'] == method and r['experiment'].endswith(ending)]
                      for ending in ['camera'] + [f'gyro {d} rad/s off' for d in OFFSETS[1:]]]
            ax.fill_between(range(len(groups)), [min(g) for g in groups], [max(g) for g in groups], color=colour, alpha=.15, lw=0)
            ax.plot(range(len(groups)), [np.median(g) for g in groups], 'o-', color=colour, lw=2, label=method)
        ax.set_xticks(range(len(OFFSETS)), [f'{d:g}' for d in OFFSETS])
        ax.set_yscale('log')
        ax.yaxis.set_major_formatter(lambda v, _: f'{v:g}')
        ax.grid(axis='y', color='#ddd8cb', lw=.8)
        ax.set_xlabel('Extra gyro offset left after the still measurement (rad/s)')
        ax.set_title(LEVELS[level])
    fig.axes[0].set_ylabel('Heading error (deg)')
    fig.axes[0].legend(loc='upper left', fontsize=10)
    save(fig, out, 'gyro offset sweep')


def save(fig, out, name):
    for ending in ('png', 'pdf'):
        fig.savefig(out / f"{name.replace(' ', '_')}.{ending}", dpi=170)


def replay_file(samples):
    return replay(Run(samples, robot_config()))


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    runs = []
    for batch in sys.argv[2:]:
        for samples in sorted(Path(batch).glob('task*/*-samples.jsonl')):
            result = json.loads(samples.with_name(samples.name.replace('-samples', '-summary').replace('.jsonl', '.json')).read_text())
            if result['reason'] != 'mission_finish':
                print(f"left out {samples.parent.name}: {result['reason']}")
                continue
            runs.append(samples)
    with Pool(min(5, len(runs))) as pool:
        rows = [row for rows in pool.map(replay_file, runs, chunksize=1) for row in rows]
    lines = summary(rows)
    for name, data in (('every_run', rows), ('summary', lines)):
        with (out / f'{name}.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, list(data[0]))
            writer.writeheader()
            writer.writerows(data)
    split = ['following a lane', 'changing lane']
    for experiment, quantity, parts in (('encoder and IMU', 'distance (cm)', ['whole run']), ('encoder and IMU', 'heading (deg)', ['whole run']),
                                        ('gyro and camera', 'heading (deg)', split), ('gyro and camera', 'sideways (cm)', split),
                                        ('with and without the filter', 'position (cm)', ['whole run'])):
        draw(rows, out, experiment, quantity, parts)
    draw_offsets(rows, out)
    for r in lines:
        if r['part'] != 'whole run' and not r['experiment'].endswith('camera'):
            continue
        print(f"{r['experiment']} | {r['quantity']} | {LEVELS[r['level']]} | {r['part']} | {r['method']}: "
              f"{r['median']:.2f} ({r['best']:.2f} to {r['worst']:.2f}), {r['runs']} runs")


if __name__ == '__main__':
    main()
