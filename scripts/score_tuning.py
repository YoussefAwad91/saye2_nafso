"""Truth-only offline whole-envelope scoring; no navigation publisher."""
import json, math
from pathlib import Path
import re
from run_data import robot_config
from summarize_run import rectangle, separation, pose

ROBOT = robot_config()
START = {1: (0.15, 0.0), 2: (0.15, -0.2)}   # where sim.launch.py places the car
CORNER = math.hypot(max(ROBOT['front'], ROBOT['rear']), ROBOT['half_width'])   # farthest corner from the axle


def geometry(sample, task=2):
    _, x, y, yaw = sample
    poly = rectangle(x, y, yaw, ROBOT['rear'], ROBOT['front'], ROBOT['half_width'])
    road = (0.4 if task == 2 else 0.2) - 0.01 - max((abs(v[1]) for v in poly))
    boxes = [rectangle(x, y, 0, 0.1, 0.1, 0.1) for x, y in [(4, -0.2), (8, 0.2)]] if task == 2 else []
    return (road, min((separation(poly, b) for b in boxes), default=1000000000.0),
            min((v[0] for v in poly)))


def between(truth, velocities, clearances):
    """Smallest clearance the car can have had between recorded poses.

    A corner that covers a path of length s between two poses is never farther than s/2 from one of them.
    """
    low = math.inf
    for i in range(1, len(truth)):
        dt = truth[i][0] - truth[i - 1][0]
        speed = max(v + CORNER * abs(w) for _, v, w in velocities[i - 1:i + 1])
        low = min(low, min(clearances[i - 1:i + 1]) - speed * max(dt, 0) / 2)
    return low


NOT_OURS = ('gazebo-', 'parameter_bridge-')


def closing_problems(log):
    """Programs that crashed while closing, or that never reported closing.

    Gazebo and its bridge to ROS are left out once told to close: they often crash then, after the drive is over.
    """
    started = set(re.findall(r'\[([\w.-]+)\]: process started with pid', log))
    clean = set(re.findall(r'\[([\w.-]+)\]: process has finished cleanly', log))
    told = 'user interrupted with ctrl-c' in log
    return sorted(p for p in started - clean if not (told and p.startswith(NOT_OURS)))


def score(samples, summary, task=2):
    truth = []
    road = box = 1000000000.0
    roads, gaps_to_box = [], []
    finish = None
    active = False
    cycles = 0
    invalid = lanes = 0
    lane_times = []
    camera = []
    cmd = None
    finished = False
    actuator = {}
    stale_stops = 0
    last_lane = None
    velocities = []
    finite = True
    for line in Path(samples).open():
        row = json.loads(line)
        t, m = (row['topic'], row['message'])
        if t == 'evaluation/ground_truth':
            v = pose(m)
            truth.append(v)
            tw = m['twist']['twist']
            velocities.append((v[0], math.hypot(tw['linear']['x'], tw['linear']['y']),
                               tw['angular']['z']))
            finite = finite and all((math.isfinite(x) for x in v + velocities[-1]))
            r, b, rear = geometry(v, task)
            road = min(road, r)
            box = min(box, b)
            roads.append(r)
            gaps_to_box.append(b)
            if finish is None and rear >= 10:
                finish = v[0]
        elif t == 'lane_change_active':
            if active and (not m['data']):
                cycles += 1
            active = m['data']
        elif t == 'mission_finished':
            finished = m['data']
        elif t in ('wheel_commands/left', 'wheel_commands/right'):
            actuator[t] = m['data']
        elif t == 'mission_stop' and m['data'] and (not finished):
            if truth and (last_lane is None or truth[-1][0] - last_lane > 0.5):
                stale_stops += 1
        elif t == 'cmd_vel':
            cmd = (m['linear']['x'], m['angular']['z'])
        elif t == 'lane_info':
            lanes += 1
            invalid += not m['lane_detected']
            h = m['header']['stamp']
            last_lane = h['sec'] + h['nanosec'] * 1e-09
            lane_times.append(last_lane)
        elif t == 'evaluation/camera_stamp':
            h = m['header']['stamp']
            camera.append(h['sec'] + h['nanosec'] * 1e-09)
    reasons = []
    if not truth:
        reasons.append('missing_truth')
    if not finite:
        reasons.append('nonfinite_truth')
    if truth and any((b[0] - a[0] > 0.15 or b[0] < a[0] for a, b in zip(truth, truth[1:]))):
        reasons.append('truth_coverage_gap')
    if truth and (math.dist(truth[0][1:3], START[task]) > 0.01 or abs(truth[0][3]) > 0.02):
        reasons.append('start_not_recorded')
    if len(actuator) != 2 or any((v != 0.0 for v in actuator.values())):
        reasons.append('effective_actuator_not_zero')
    tail = [v for v in velocities if truth and v[0] >= truth[-1][0] - 0.5]
    if not tail or tail[-1][0] - tail[0][0] < 0.4 or any((abs(v) > 0.02 or abs(w) > 0.05 for _, v,
                                                          w in tail)):
        reasons.append('physical_stop_not_settled')
    if summary.get('stops'):
        reasons.append('stopped_by_hand')
    if summary['reason'] != 'mission_finish':
        reasons.append('incomplete_run')
    if finish is None or not truth or geometry(truth[-1])[2] < 10:
        reasons.append('rear_not_finished')
    if truth and any((geometry(v)[2] < 10 for v in truth if v[0] >= truth[-1][0] - 0.5)):
        reasons.append('finish_not_sustained')
    if road < 0:
        reasons.append('outer_tape_overlap')
    elif between(truth, velocities, roads) < 0:
        reasons.append('outer_tape_too_close_to_tell')
    if box <= 0:
        reasons.append('box_overlap')
    elif between(truth, velocities, gaps_to_box) <= 0:
        reasons.append('box_too_close_to_tell')
    if task == 2 and (cycles != 2 or active):
        reasons.append('two_settled_changes_missing')
    if task == 1 and (cycles or active):
        reasons.append('unexpected_lane_change')
    if not finished:
        reasons.append('mission_not_finished')
    if cmd != (0.0, 0.0):
        reasons.append('final_command_not_zero')
    log = Path(samples).with_name(Path(samples).name.replace('-samples.jsonl',
        '-launch.log')).read_text()
    stuck = [line for line in log.splitlines() if 'failed to terminate' in line and not any('[' + p in line for p in NOT_OURS)]
    if stuck or 'Traceback (most recent call last)' in log or 'Lane change failed' in log:
        reasons.append('runtime_or_control_failure')
    # Only `create`, which places the car, may end before the run is told to stop.
    running = log.split('user interrupted with ctrl-c')[0]
    if set(re.findall(r'\[([\w.-]+)-\d+\]: process has (?:died|finished)', running)) - {'create'}:
        reasons.append('program_ended_early')
    if summary.get('settings_problems'):
        reasons.append('settings_not_confirmed')
    if closing_problems(log):
        reasons.append('program_closed_badly')
    if summary['launch_exit'] != 0:
        reasons.append('launch_exit')
    gaps = [b - a for a, b in zip(lane_times, lane_times[1:])]
    return dict(passed=not reasons, failure=';'.join(reasons),
                minimum_box_clearance_m=box if truth else None,
                worst_lane_tape_overshoot_m=max(0.0, -road) if truth else None,
                minimum_outer_tape_clearance_m=road if truth else None,
                finish_time_s=finish - truth[0][0] if finish is not None else None,
                lane_detection_dropouts=invalid, lane_messages=lanes,
                lane_message_gap_over_200ms=sum((g > 0.200001 for g in gaps)),
                max_lane_message_gap_s=max(gaps, default=0),
                camera_fps=(len(camera) - 1) / (camera[-1] - camera[0]) if len(camera) > 1
                and camera[-1] > camera[0] else None, stale_lane_stop_samples=stale_stops,
                settled_changes=cycles, truth_final=truth[-1] if truth else None,
                wall_s=summary['wall_s'], reason=summary['reason'])
