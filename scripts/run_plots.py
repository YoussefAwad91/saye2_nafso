#!/usr/bin/env python3
"""Plots, result and export folder for one simulation run.

Usage: run_plots.py RUN_FOLDER_OR_SAMPLES_FILE [OUTPUT_FOLDER]
"""
import csv
import json
import math
from pathlib import Path
import shutil
import sys

import numpy as np
from matplotlib import rcParams
from matplotlib.figure import Figure
from matplotlib.patches import Ellipse, Polygon

import score_tuning
from run_data import BOXES, BOX_HALF, FINISH_LINE_M, IDEAL_INSIDE, ROOT, RunData, measure, robot_config, table

INK, GREY, PAPER = '#26241f', '#8b877d', '#f6f5f2'
TRUE, FILTER, WHEELS, RAW, BOX = INK, '#c8501e', '#6b4fa0', '#8f8b80', '#b9a26a'
rcParams.update({'font.size': 12, 'font.family': 'DejaVu Sans', 'axes.spines.top': False, 'axes.spines.right': False,
                 'axes.edgecolor': GREY, 'axes.labelcolor': INK, 'text.color': INK, 'xtick.color': INK,
                 'ytick.color': INK, 'axes.titlelocation': 'left', 'axes.titlesize': 13, 'legend.frameon': False,
                 'axes.facecolor': PAPER, 'figure.facecolor': PAPER, 'pdf.fonttype': 42, 'svg.fonttype': 'none'})

TAPE_END_M = 12.0     # src/gazebo/worlds: the tapes run from 0 to 12 m
NOISE_NAMES = {'false': 'clean', 'true': 'normal noise', 'harsh': 'harsh noise'}

REASONS = {
    'rear_not_finished': 'the back of the car stopped before the 10 m line',
    'finish_not_sustained': 'the car did not stay past the 10 m line',
    'outer_tape_overlap': 'the car crossed the outer tape',
    'box_overlap': 'the car touched a box',
    'two_settled_changes_missing': 'the lane changes were not both completed',
    'unexpected_lane_change': 'the car changed lane on the single-lane road',
    'mission_not_finished': 'the car never declared the run finished',
    'incomplete_run': 'the run was stopped or ran out of time',
    'final_command_not_zero': 'the last speed command was not zero',
    'effective_actuator_not_zero': 'the wheels were still being driven at the end',
    'physical_stop_not_settled': 'the car was still moving at the end',
    'runtime_or_control_failure': 'a program reported an error',
    'stopped_by_hand': 'the car was stopped by hand on the way',
    'settings_not_confirmed': 'a program did not confirm the settings it was given',
    'start_not_recorded': 'the recording began after the car had moved',
    'outer_tape_too_close_to_tell': 'the car came too close to the outer tape to be sure it did not cross',
    'box_too_close_to_tell': 'the car came too close to a box to be sure it did not touch',
    'program_closed_badly': 'a program crashed or did not close at the end',
    'program_ended_early': 'a program closed before the run was over',
    'launch_exit': 'the simulator did not close cleanly',
    'truth_coverage_gap': 'the recording has a gap', 'missing_truth': 'nothing was recorded',
    'nonfinite_truth': 'the recording has invalid numbers'}


def rectangle(ax, x, y, yaw, cfg, **style):
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(-cfg['rear'], -cfg['half_width']), (cfg['front'], -cfg['half_width']),
               (cfg['front'], cfg['half_width']), (-cfg['rear'], cfg['half_width'])]
    patch = Polygon([(x + a * c - b * s, y + a * s + b * c) for a, b in corners], closed=True, **style)
    ax.add_patch(patch)
    return patch


def ellipse_patch(x, y, pxx, pxy, pyy, k=2.0, **style):
    values, vectors = np.linalg.eigh([[pxx, pxy], [pxy, pyy]])
    angle = math.degrees(math.atan2(vectors[1, 1], vectors[0, 1]))
    return Ellipse((x, y), 2 * k * math.sqrt(max(values[1], 0)), 2 * k * math.sqrt(max(values[0], 0)), angle=angle, **style)


def draw_road(ax, task):
    for y in ((-.4, 0, .4) if task == 2 else (-.2, .2)):
        ax.plot([0, TAPE_END_M], [y, y], color='#c9a400', lw=2, ls=(0, (6, 4)) if task == 2 and y == 0 else '-', zorder=1)
    ax.plot([FINISH_LINE_M] * 2, [-.4, .4] if task == 2 else [-.2, .2], color=INK, lw=1.5, zorder=1)
    if task == 2:
        for x, y in BOXES:
            ax.add_patch(Polygon([(x - BOX_HALF, y - BOX_HALF), (x + BOX_HALF, y - BOX_HALF),
                                  (x + BOX_HALF, y + BOX_HALF), (x - BOX_HALF, y + BOX_HALF)], color=BOX, zorder=2))


SENSORS = ['Range sensor', 'Gyro', 'Wheel sensors', 'Camera']


def sensor_series(run, tab, name, cfg):
    """(y label, raw t, raw y, processed t, processed y, processed label, truth y at processed t)"""
    t = tab['time_s']
    if name == 'Range sensor':
        raw = np.array([(a, np.nan if b is None else b) for a, b, _ in run.range], float).reshape(-1, 2)
        front = np.full(len(t), np.nan)
        if run.task == 2:
            sensor = tab['true_x_m'] + cfg['sensor_x'] * np.cos(tab['true_yaw_rad'])
            for x, y in reversed(BOXES):
                ahead = (x - BOX_HALF - sensor > 0) & (np.abs(tab['true_y_m'] - y) < BOX_HALF)
                front = np.where(ahead, x - BOX_HALF - sensor, front)
            front = np.where(front < 1.5, front, np.nan)
        return 'Distance ahead (m)', raw[:, 0], np.where(np.isinf(raw[:, 1]), np.nan, raw[:, 1]), t, None, None, front
    if name == 'Gyro':
        raw = np.array(run.gyro, float).reshape(-1, 2)
        return 'Turning speed (rad/s)', raw[:, 0], raw[:, 1], t, tab['est_yaw_rate_rps'], 'Filter', None
    if name == 'Wheel sensors':
        raw = np.array(run.wheels, float).reshape(-1, 3)
        return 'Forward speed (m/s)', raw[:, 0], cfg['radius'] * (raw[:, 1] + raw[:, 2]) / 2, t, tab['est_speed_mps'], 'Filter', tab['true_speed_mps']
    raw = np.array([(a, c) for a, seen, c, *_ in run.lane if seen], float).reshape(-1, 2)
    return 'Lane centre, left of the car (m)', raw[:, 0], raw[:, 1], t, None, None, lane_offset(run, tab)


def lane_offset(run, tab):
    """Where the lane centre is, left positive: the camera's own sign. Gap where the nearest lane swaps."""
    if run.task == 1:
        return -tab['true_y_m']
    offset = np.where(tab['true_y_m'] > 0, .2, -.2) - tab['true_y_m']
    offset[1:][np.abs(np.diff(offset)) > .2] = np.nan
    return offset


def draw_sensor(ax, run, tab, name, cfg, window=None):
    label, rt, ry, t, py, plabel, truth = sensor_series(run, tab, name, cfg)
    if window:
        rt, ry = rt[rt >= window[0]], ry[rt >= window[0]]
        keep = t >= window[0]
        t, py, truth = t[keep], None if py is None else py[keep], None if truth is None else truth[keep]
    ax.plot(rt, ry, '.', ms=4, color=RAW, label='Sensor reading')
    if truth is not None:
        ax.plot(t, truth, color=TRUE, lw=1.6, label='True value', zorder=4)
    if py is not None:
        ax.plot(t, py, color=FILTER, lw=1.8, label=plabel)
    if name == 'Range sensor':
        missing = [a for a, b, _ in run.range if b is not None and math.isnan(b) and (not window or a >= window[0])]
        ax.plot(missing, [0.02] * len(missing), '|', ms=9, color=INK, label='Reading missing')
        ax.set_ylim(0, 1.4)
    ax.set_xlabel('Time (s)')
    ax.set_ylabel(label)
    ax.grid(color='#dddad2', lw=.7)
    ax.legend(loc='upper left', ncol=4, fontsize=10, borderaxespad=0, bbox_to_anchor=(0, 1.13), handlelength=1.3, columnspacing=1.2)


def _figure(height=4.2):
    fig = Figure(figsize=(10, height), layout='constrained')
    return fig, fig.add_subplot()


def _style(ax, x, y):
    ax.set_xlabel(x)
    ax.set_ylabel(y)
    ax.grid(color='#dddad2', lw=.7)


def fig_path(run, tab, result, cfg):
    fig, ax = _figure(4.6)
    draw_road(ax, run.task)
    ax.plot(tab['wheel_only_x_m'], tab['wheel_only_y_m'], color=WHEELS, lw=1.8, ls='--', label='Wheels only')
    ax.plot(tab['true_x_m'], tab['true_y_m'], color=TRUE, lw=2.2, label='True path')
    ax.plot(tab['est_x_m'], tab['est_y_m'], color=FILTER, lw=1.8, label='Filter: wheels and gyro')
    ax.set_title('Path of the car (sideways scale stretched)')
    low = max(-1.2, min(-.6, np.nanmin(tab["wheel_only_y_m"]) - .1))   # keep the road readable when the wheels drift metres away
    ax.set_ylim(low, min(1.2, max(.6, np.nanmax(tab["wheel_only_y_m"]) + .1)))
    ax.set_xlim(0, 11.3)
    _style(ax, 'Along the road (m)', 'Across the road (m)')
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.18), ncol=3)
    return fig


def fig_stop(run, tab, result, cfg):
    """Close-up of the end: where the car is, where it thinks it is, how sure it is."""
    fig, ax = _figure(4.6)
    draw_road(ax, run.task)
    i = -1
    rectangle(ax, tab['true_x_m'][i], tab['true_y_m'][i], tab['true_yaw_rad'][i], cfg, fc='#cfcbc0', ec=TRUE, lw=2, label='Where the car is', zorder=3)
    rectangle(ax, tab['est_x_m'][i], tab['est_y_m'][i], tab['est_yaw_rad'][i], cfg, fc='none', ec=FILTER, lw=2, ls='--', label='Where it believes it is', zorder=4)
    ax.add_patch(ellipse_patch(tab['est_x_m'][i], tab['est_y_m'][i], tab['sigma_x_m'][i] ** 2, tab['cov_xy_m2'][i],
                               tab['sigma_y_m'][i] ** 2, fc=FILTER, ec=FILTER, alpha=.5, label='2σ ellipse', zorder=5))
    x = (tab['true_x_m'][i] + tab['est_x_m'][i]) / 2
    ax.set_xlim(min(x - .7, 9.8), max(x + .7, 10.2))
    ax.set_ylim(-.5, .5)
    ax.set_aspect('equal')
    ax.annotate('10 m line', (FINISH_LINE_M, -.47), xytext=(5, 0), textcoords='offset points')
    ax.set_title('Where the car stopped')
    _style(ax, 'Along the road (m)', 'Across the road (m)')
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.14), ncol=3)
    return fig


def fig_lane(run, tab, result, cfg):
    fig, ax = _figure()
    active = tab['lane_change_active'] == 1
    ax.fill_between(tab['time_s'], 0, 1, where=active, transform=ax.get_xaxis_transform(), color='#e6e2d8', label='Changing lane, not scored', lw=0)
    ax.axhline(0, color=GREY, lw=1)
    ax.plot(tab['time_s'], 100 * tab['lane_centre_error_m'], color=TRUE, lw=1.8, label='Distance from lane centre')
    ax.set_title(f"Lane-centre error, {100 * result['lane_centre_error_rms_m']:.1f} cm RMS")
    _style(ax, 'Time (s)', 'Left of centre (cm)')
    ax.legend(loc='best')
    return fig


def fig_position(run, tab, result, cfg):
    fig, ax = _figure()
    error = np.hypot(tab['est_x_m'] - tab['true_x_m'], tab['est_y_m'] - tab['true_y_m'])
    wheel = np.hypot(tab['wheel_only_x_m'] - tab['true_x_m'], tab['wheel_only_y_m'] - tab['true_y_m'])
    ax.plot(tab['time_s'], wheel, color=WHEELS, lw=1.8, ls='--', label=f"Wheels only, {result['wheel_only_position_error_rms_m']:.2f} m RMS")
    ax.plot(tab['time_s'], error, color=FILTER, lw=1.8, label=f"Wheels and gyro, {result['position_error_rms_m']:.2f} m RMS")
    ax.set_title('Position error')
    _style(ax, 'Time (s)', 'Distance from the true position (m)')
    ax.legend(loc='upper left')
    return fig


def fig_confidence(run, tab, result, cfg):
    fig, ax = _figure()
    ax.fill_between(tab['time_s'], -200 * tab['sigma_x_m'], 200 * tab['sigma_x_m'], color=FILTER, alpha=.3, lw=0, label='What the filter claims, ±2σ')
    ax.plot(tab['time_s'], 100 * (tab['est_x_m'] - tab['true_x_m']), color=TRUE, lw=1.8, label='Real forward error')
    ax.set_title(f"Inside the 2σ ellipse {result['inside_2sigma_percent']:.0f}% of the time, should be {IDEAL_INSIDE:.0f}%")
    _style(ax, 'Time (s)', 'Forward position error (cm)')
    ax.legend(loc='upper left')
    return fig


def _sensor_figure(name):
    def make(run, tab, result, cfg):
        fig, ax = _figure()
        draw_sensor(ax, run, tab, name, cfg)
        return fig
    return make


FIGURES = {
    'Path': ('path', fig_path), 'Where it stopped': ('stop', fig_stop), 'Lane-centre error': ('lane_error', fig_lane),
    'Position error': ('position_error', fig_position), 'Filter confidence': ('filter_confidence', fig_confidence),
    'Range sensor': ('range_sensor', _sensor_figure('Range sensor')), 'Gyro': ('gyro', _sensor_figure('Gyro')),
    'Wheel sensors': ('wheel_sensors', _sensor_figure('Wheel sensors')), 'Camera': ('camera', _sensor_figure('Camera'))}


def find_samples(path):
    path = Path(path)
    return path if path.is_file() else sorted(path.glob('*-samples.jsonl'))[0]


def judge(samples, run, tab, cfg):
    """Existing pass rule plus the measured numbers, in one dictionary."""
    samples = Path(samples)
    result = dict(task=run.task)
    parts = samples.name.replace('-samples.jsonl', '').split('-')
    result.update(noise=NOISE_NAMES.get(parts[1], parts[1]), seed=int(parts[2]))
    summary_file = samples.with_name(samples.name.replace('-samples.jsonl', '-summary.json'))
    if summary_file.exists():
        s = score_tuning.score(samples, json.loads(summary_file.read_text()), run.task)
        tape = s['minimum_outer_tape_clearance_m']
        result.update(passed=s['passed'], reasons=[REASONS.get(r, r) for r in s['failure'].split(';') if r],
                      finish_time_s=s['finish_time_s'], outer_tape_clearance_m=tape, tape_touched=tape is not None and tape < 0,
                      closest_gap_to_box_m=s['minimum_box_clearance_m'] if run.task == 2 else None)
        if len(run.truth):
            result['rear_past_line_m'] = score_tuning.geometry(run.truth[-1][:4], run.task)[2] - FINISH_LINE_M
    result.update(measure(run, tab, cfg))
    settings = samples.with_name('settings.json')
    if settings.exists() and json.loads(settings.read_text())['changed']:
        result.pop('smallest_safe_distance_at_start_m', None)   # worked out for the normal settings only
    return result


def headline(result):
    if 'passed' not in result:
        return 'Run not finished'
    if result['passed']:
        return 'Passed'
    short = -result.get('rear_past_line_m', 0)
    reasons = list(result['reasons'])
    if reasons == [REASONS['stopped_by_hand']]:
        return 'Finished, but not counted as a pass: you stopped the car on the way'
    if REASONS['incomplete_run'] in reasons and short > 0:   # the other end-of-run rules say nothing new here
        hit = [r for r in reasons if r in (REASONS['outer_tape_overlap'], REASONS['box_overlap'])]
        return ', '.join([f'Stopped early, {10 - short:.1f} m along the road'] + hit)
    if REASONS['rear_not_finished'] in reasons and result.get('noise') and short < 1:
        reasons = [f'stopped {100 * short:.0f} cm before the 10 m line'] + [
            r for r in reasons if r not in (REASONS['rear_not_finished'], REASONS['finish_not_sustained'])]
    return 'Failed: ' + ', '.join(reasons)


def card(result):
    """(label, value) pairs for the result card, in reading order."""
    def cm(v):
        return 'none' if v is None else f'{100 * v:.1f} cm'
    rows = [('Lane-centre error', f"{cm(result['lane_centre_error_rms_m'])} RMS, {cm(result['lane_centre_error_worst_m'])} worst"),
            ('Outer tape', 'not judged' if 'tape_touched' not in result else 'touched' if result['tape_touched'] else f"never touched, {cm(result['outer_tape_clearance_m'])} to spare")]
    if result['task'] == 2:
        rows.append(('Closest gap to a box', cm(result.get('closest_gap_to_box_m'))))
        gaps = result.get('nose_to_box_at_lane_change_start_m') or []
        need = result.get('smallest_safe_distance_at_start_m')
        rows.append(('Box ahead when it turned', (' and '.join(f'{g:.2f} m' for g in gaps) or 'never turned') + (f', needs {need:.2f} m' if need else '')))
    rows += [('Position error, wheels only', f"{result['wheel_only_position_error_rms_m']:.2f} m RMS"),
             ('Position error, with gyro', f"{result['position_error_rms_m']:.2f} m RMS"),
             ('Inside the 2σ ellipse', f"{result['inside_2sigma_percent']:.0f}% of the time, should be {IDEAL_INSIDE:.0f}%"),
             ('Finish time', 'did not finish' if not result.get('finish_time_s') else f"{result['finish_time_s']:.1f} s")]
    fps = result['camera_frames_per_s']
    small = [('Camera', 'none' if fps is None else f'{fps:.1f} frames/s'),
             ('Range readings missing', f"{result['missing_range_percent']:.0f}%"),
             ('Times it held still', str(result['holds_after_start']))]
    return rows, small


def analyse(samples):
    cfg = robot_config()
    run = RunData.load(samples)
    tab = table(run, cfg)
    return run, tab, judge(samples, run, tab, cfg), cfg


def export(samples, out=None):
    samples = find_samples(samples)
    out = Path(out) if out else samples.parent / 'export'
    out.mkdir(parents=True, exist_ok=True)
    run, tab, result, cfg = analyse(samples)
    (out / 'summary.json').write_text(json.dumps(dict(result=headline(result), **result), indent=2))
    with (out / 'timeseries.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(tab)
        writer.writerows([['' if isinstance(v, float) and math.isnan(v) else round(float(v), 6) for v in row] for row in zip(*tab.values())])
    plots = out / 'plots'
    plots.mkdir(exist_ok=True)
    for name, make in FIGURES.values():
        fig = make(run, tab, result, cfg)
        fig.savefig(plots / f'{name}.png', dpi=200)
        fig.savefig(plots / f'{name}.pdf')
    settings = out / 'settings'
    settings.mkdir(exist_ok=True)
    (settings / 'run.json').write_text(json.dumps(dict(
        task=run.task, noise=result['noise'], seed=result['seed'], samples=samples.name,
        harsh_values_from_seed=harsh_values(result['seed']) if result['noise'] == 'harsh noise' else None), indent=2))
    shutil.copy2(ROOT / 'src/gazebo/config/sim_params.yaml', settings)
    shutil.copy2(ROOT / 'src/description/config/robot_params.yaml', settings)
    for name in ('actual-resolved-params.json', 'effective-extra-params.yaml', 'settings.json'):
        if (samples.parent / name).exists():
            shutil.copy2(samples.parent / name, settings)
    for name in ('ros_graph.svg', 'ros_graph.pdf', 'ros_graph_full.svg', 'ros_graph_full.pdf', 'ros_nodes.csv'):
        source = graph_folder(run.task, samples.name.split('-')[1]) / name
        if source.exists():
            shutil.copy2(source, out)
    return out, result


def graph_folder(task, noisy):
    """Node graphs taken from the running system, one per kind of run."""
    return ROOT / 'results/node_graph' / f'task{task}_{noisy}'


def harsh_values(seed):
    sys.path.insert(0, str(ROOT / 'src/gazebo/scripts'))
    from harsh_model import scenario
    return scenario(seed)


if __name__ == '__main__':
    folder, outcome = export(*sys.argv[1:3])
    print(headline(outcome))
    for label, value in card(outcome)[0] + card(outcome)[1]:
        print(f'  {label}: {value}')
    print(folder)
