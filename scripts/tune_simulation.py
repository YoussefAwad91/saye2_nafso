#!/usr/bin/env python3
"""Search the lane-change settings of Task 2, one simulation at a time.

Every trial runs evaluate_simulation.py with one YAML of changed settings, is scored by
score_tuning.py and is saved with the source it used. An interrupted search resumes.
"""
import argparse, csv, hashlib, json, math, os, random, signal, subprocess, sys, time
from pathlib import Path
import yaml
from score_tuning import score
KEYS = ['cruise_speed_mps', 'max_angular_speed_rps', 'lane_change_heading_gain', 'lateral_gain',
        'heading_gain']
RANGES = [(0.2, 0.5), (0.3, 0.8), (2.0, 8.0), (1.0, 4.0), (0.5, 3.0)]
SEEDS = [21, 22, 23]


def settings():
    rng = random.Random(20261221)
    columns = []
    for lo, hi in RANGES:
        values = [lo + (hi - lo) * (i + rng.random()) / 29 for i in range(29)]
        rng.shuffle(values)
        columns.append(values)
    values = [[0.25, 0.3, 8.0, 2.5, 1.5]] + list(zip(*columns))
    return [dict(id=f'coarse-{i:02}', stage='coarse',
                 params=dict(zip(KEYS, map(lambda x: round(x, 5), v)))) for i, v in enumerate(values)]


def rank(group):
    passed = sum((r['passed'] for r in group))
    progress = min((r['truth_final'][1] if r.get('truth_final') else -1 for r in group))
    clearance = min((r.get('minimum_box_clearance_m') or -1 for r in group))
    finish = max((r.get('finish_time_s') or 1000000.0 for r in group))
    return (-passed, finish if passed == 3 else -progress, -clearance)


def groups(rows):
    result = {}
    for row in rows:
        if row['noise'] == 'harsh':
            result.setdefault(row['setting'], []).append(row)
    return {k: v for k, v in result.items() if len(v) == 3 and {r['seed'] for r in v} == set(SEEDS)}


def refine(coarse, rows):
    gs = groups(rows)
    parents = sorted([s for s in coarse if s['id'] in gs], key=lambda s: rank(gs[s['id']]))[:3]
    if not parents:
        raise RuntimeError('No completed three-seed coarse group')
    rng = random.Random(6329)
    result = []
    for i in range(30):
        parent = parents[i % len(parents)]
        v = []
        for key, (lo, hi), width in zip(KEYS, RANGES, [0.04, 0.1, 1.0, 0.5, 0.4]):
            v.append(round(max(lo, min(hi, parent['params'][key] + rng.uniform(-width, width))), 5))
        result.append(dict(id=f'refine-{i:02}', stage='refine', parent=parent['id'],
                           params=dict(zip(KEYS, v))))
    return result


def artifacts(out, rows, plan):
    if rows:
        columns = ['setting', 'stage', 'noise', 'seed', 'campaign', 'run', 'loaded_model_sha256',
                   'override_sha256', 'actual_resolved_params_sha256', *KEYS, 'passed', 'failure',
                   'minimum_box_clearance_m', 'minimum_outer_tape_clearance_m',
                   'worst_lane_tape_overshoot_m', 'finish_time_s', 'lane_detection_dropouts',
                   'lane_messages', 'lane_message_gap_over_200ms', 'max_lane_message_gap_s',
                   'camera_fps', 'stale_lane_stop_samples', 'settled_changes', 'wall_s', 'reason']
        with (out / 'results.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=columns, extrasaction='ignore')
            w.writeheader()
            w.writerows(rows)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 6))
    gs = groups(rows)
    for s in plan:
        g = gs.get(s['id'], [])
        n = sum((r['passed'] for r in g))
        color = 'green' if len(g) == 3 and n == 3 else 'orange' if n else 'red' if len(g) == 3 else 'lightgray'
        ax.scatter(s['params'][KEYS[0]], s['params'][KEYS[2]], color=color, edgecolors='black', s=60)
        ax.annotate(s['id'].replace('coarse-', 'c').replace('refine-', 'r'),
                    (s['params'][KEYS[0]], s['params'][KEYS[2]]), fontsize=6)
    ax.set(xlabel='Cruise speed (m/s)', ylabel='Lane-change heading gain',
           title='Harsh noise: green=3/3, orange=partial, red=0/3, gray=untested/incomplete\n'
                 'Each labelled point is one complete setting; other gains/cap vary, no grid-cell aggregation')
    fig.tight_layout()
    fig.savefig(out / 'pass-map.png', dpi=160)
    plt.close(fig)
    (out / 'state.json').write_text(json.dumps(dict(rows=rows, plan=plan), indent=2))
    winners = [s for s in plan if s['id'] in gs and all((r['passed'] for r in gs[s['id']]))]
    winners.sort(key=lambda s: rank(gs[s['id']]))
    lines = ['# Task2 tuning results', '',
             f'Recorded trial rows (including diagnostic runs): {len(rows)}. All-seed harsh passes: '
             f'{len(winners)}. Seeds21/22/23 are tuning seeds, not holdout evidence.', '',
             'Ranking: lowest worst-seed truth rear-envelope finish time, then '
             'largest worst-seed box clearance. No missing/incomplete seed counts as pass.']
    for i, s in enumerate(winners[:2]):
        lines += ['', f"{('Winner' if i == 0
                          else 'Runner-up')}: `{s['id']}`, parameters `{s['params']}`, worst finish {max((r['finish_time_s'] for r in gs[s['id']])):.3f}s."]
    if not winners:
        lines += ['', 'No setting currently passes every harsh seed. No fastest passing setting '
                  'can be claimed. Short ToF/latency and unchanged maneuver geometry may be '
                  'limiting; individual failed traces must support that interpretation.']
    lines += ['', 'Exact overrides, launch logs, source hashes, per-run scoring and raw samples are under '
              'runs/. Clean/current winner checks are listed in results.csv; untested or '
              'failed checks are not implied passes. Slip is an effective encoder/ground-speed '
              'approximation, not validated tire physics. Noise forcing is seeded; ROS/Gazebo scheduling is not bitwise '
              'deterministic.']
    (out / 'RESULTS.md').write_text('\n'.join(lines) + '\n')


def source_identity():
    root = Path(__file__).resolve().parents[1]
    return {str(f.relative_to(root)): hashlib.sha256(f.read_bytes()).hexdigest()
            for folder in ['src', 'scripts'] for f in (root / folder).rglob('*') if f.is_file()
            and '__pycache__' not in str(f) and ('.egg-info' not in str(f))}


def eligible(row, campaign, identity, setting=None):
    if row.get('campaign') != campaign or row.get('source_identity') != identity:
        return False
    if row.get('noise') not in ['clean', 'current', 'harsh'] or row.get('seed') not in SEEDS:
        return False
    if setting is None:
        return True
    return row.get('setting') == setting['id'] and row.get('stage') == setting['stage'] and all((row.get(k) == v for k, v in setting['params'].items()))


def campaign_plan(out, campaign, identity, coarse):
    path = out / f'{campaign}-plan.json'
    expected = dict(campaign=campaign, source_identity=identity, coarse=coarse)
    if path.exists():
        saved = json.loads(path.read_text())
        if any((saved.get(k) != v for k, v in expected.items())):
            raise RuntimeError('Immutable campaign plan/source mismatch; use a new campaign')
        return (path, saved)
    path.write_text(json.dumps(expected, indent=2))
    return (path, expected)


def trial(setting, noise, seed, args):
    run = args.output / 'runs' / f"{getattr(args, 'campaign', 'search')}-{setting['id']}-{noise}-{seed}"
    run.mkdir(parents=True, exist_ok=True)
    result = run / 'score.json'
    identity = source_identity()
    if result.exists():
        saved = json.loads(result.read_text())
        if not eligible(saved, args.campaign, identity,
                        setting) or saved.get('noise') != noise or saved.get('seed') != seed:
            raise RuntimeError(f'Saved trial identity/parameters mismatch: {run}')
        return saved
    params = run / 'override.yaml'
    params.write_text(yaml.safe_dump({'lane_controller_node': {'ros__parameters': setting['params']}}))
    (run / 'source-before.json').write_text(json.dumps(identity, indent=2))
    defaults = yaml.safe_load((Path(__file__).resolve().parents[1] / 'src/gazebo/config/sim_params.yaml').read_text())
    defaults['lane_controller_node']['ros__parameters'].update(setting['params'])
    (run / 'expected-resolved-params.yaml').write_text(yaml.safe_dump(defaults))
    metadata = dict(run=str(run), setting=setting['id'], stage=setting['stage'], noise=noise, seed=seed,
                    **setting['params'])
    noisy = {'clean': 'false', 'current': 'true', 'harsh': 'harsh'}[noise]
    command = [sys.executable, str(Path(__file__).with_name('evaluate_simulation.py')), '--task', '2',
               '--noisy', noisy, '--seed', str(seed), '--output', str(run), '--extra-params',
               str(params), '--fail-fast']
    env = dict(os.environ, ROS_DOMAIN_ID='89', GZ_PARTITION='auto21_tuning')
    with (run / 'driver.log').open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env,
                                   start_new_session=True)
        try:
            process.wait()
        except BaseException:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=8)
            raise
    if process.returncode:
        raise RuntimeError(f'Evaluator failed: {run}')
    name = f'task2-{noisy}-{seed}'
    summary = json.loads((run / (name + '-summary.json')).read_text())
    row = dict(**metadata, **score(run / (name + '-samples.jsonl'), summary))
    after = source_identity()
    (run / 'source-after.json').write_text(json.dumps(after, indent=2))
    if after != identity or not summary.get('loaded_model_sha256'):
        row['passed'] = False
        row['failure'] += ';source_changed_or_loaded_model_missing'
    resolved = json.loads((run / 'actual-resolved-params.json').read_text())
    actual = resolved.get('/lane_controller_node', {})
    required = {'/lane_controller_node', '/mission_manager_node', '/diff_drive_controller_node',
                '/localization_node', '/lane_detector_node', '/obstacle_detector_node',
                '/sensor_noise_adapter', '/ultrasonic_sim_adapter', '/wheel_command_bridge_node'}
    if noise == 'harsh':
        required.add('/harsh_transport')
    if not required.issubset(resolved) or any((actual.get(key) != value for key,
                                               value in setting['params'].items())):
        row['passed'] = False
        row['failure'] += ';resolved_parameter_provenance_incomplete_or_mismatch'
    row['actual_resolved_params_sha256'] = hashlib.sha256((run / 'actual-resolved-params.json').read_bytes()).hexdigest()
    row['campaign'] = getattr(args, 'campaign', 'search')
    row['source_identity'] = identity
    row['loaded_model_sha256'] = summary.get('loaded_model_sha256')
    row['override_sha256'] = hashlib.sha256(params.read_bytes()).hexdigest()
    result.write_text(json.dumps(row, indent=2))
    return row


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--campaign', default='search')
    parser.add_argument('--stage', choices=['pilot', 'coarse', 'refine', 'winners', 'all'],
                        required=True)
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    coarse = settings()
    identity = source_identity()
    plan_path, pinned = campaign_plan(args.output, args.campaign, identity, coarse)
    plan = coarse + pinned.get('refine', [])
    rows = []
    by_id = {s['id']: s for s in plan}
    for path in sorted((args.output / 'runs').glob('*/score.json')):
        row = json.loads(path.read_text())
        setting = by_id.get(row.get('setting'))
        if setting and eligible(row, args.campaign, identity, setting):
            rows.append(row)

    def execute(selection, noises):
        for s in selection:
            for noise in noises:
                for seed in SEEDS:
                    row = trial(s, noise, seed, args)
                    rows[:] = [r for r in rows
                               if (r['setting'], r['noise'], r['seed']) != (row['setting'],
                                   row['noise'], row['seed'])]
                    rows.append(row)
                    artifacts(args.output, rows, plan)
                    print(json.dumps({k: row[k]
                                      for k in ['setting', 'noise', 'seed', 'passed', 'wall_s',
                                                'failure']}), flush=True)
    try:
        if args.stage == 'pilot':
            execute(coarse[:1], ['harsh'])
        if args.stage in ['coarse', 'all']:
            execute(coarse, ['harsh'])
        if args.stage in ['refine', 'winners', 'all']:
            if 'refine' not in pinned:
                pinned['refine'] = refine(coarse, rows)
                plan_path.write_text(json.dumps(pinned, indent=2))
            refinement = pinned['refine']
            plan = coarse + refinement
            (args.output / 'search-plan.json').write_text(json.dumps(plan, indent=2))
            if args.stage in ['refine', 'all']:
                execute(refinement, ['harsh'])
        if args.stage in ['winners', 'all']:
            gs = groups(rows)
            win = [s for s in plan if s['id'] in gs and all((r['passed'] for r in gs[s['id']]))]
            win.sort(key=lambda s: rank(gs[s['id']]))
            execute(win[:2], ['clean', 'current'])
    finally:
        artifacts(args.output, rows, plan)


if __name__ == '__main__':
    main()
