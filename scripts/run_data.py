"""Read an evaluator log (finished or still growing) and turn it into numbers.

Scoring only: this file reads the true position. Nothing here publishes to the robot.
"""
import json
import math
from pathlib import Path
import time

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
FINISH_LINE_M = 10.0
BOXES = [(4.0, -0.2), (8.0, 0.2)]       # Task 2 box centres; each is 0.1 x 0.1 m half-size
BOX_HALF = 0.1
STILL = 50                              # gyro readings averaged while the car stands still, as in localization_node.py
IDEAL_INSIDE = 100 * (1 - math.exp(-2))  # 2D Gaussian inside its 2-sigma ellipse: 86.5 %


def robot_config(root=ROOT):
    """Robot sizes from the one file that owns them."""
    cfg = yaml.safe_load((root / 'src/description/config/robot_params.yaml').read_text())
    return dict(radius=cfg['wheels']['radius'], track=cfg['wheels']['track'],
                rear=cfg['envelope']['rear_extent'], front=cfg['envelope']['front_extent'],
                half_width=cfg['envelope']['width'] / 2, sensor_x=cfg['sensors']['ultrasonic']['x'])


def _stamp(message):
    s = message['header']['stamp']
    return s['sec'] + s['nanosec'] * 1e-9


def _yaw(q):
    return math.atan2(2 * (q['w'] * q['z'] + q['x'] * q['y']), 1 - 2 * (q['y'] ** 2 + q['z'] ** 2))


def _read_from(path, offset, limit=None):
    """The bytes after offset. A Windows drive seen from Linux sometimes refuses one read, so try again before giving up."""
    for attempt in range(6):
        try:
            with path.open('rb') as f:
                f.seek(offset)
                return f.read(limit) if limit else f.read()
        except OSError:
            if attempt == 5:
                raise
            time.sleep(.1)


class RunData:
    """Columns grow as lines arrive, so a live run and a saved run use the same code."""

    def __init__(self, task=2):
        self.task = task
        self.now = 0.0
        self.truth = []        # t x y yaw v w
        self.estimate = []     # t x y yaw v w Pxx Pxy Pyy Pyawyaw
        self.wheels = []       # t left right (rad/s, as measured)
        self.gyro = []         # t rate
        self.accel = []        # t forward acceleration
        self.range = []        # t distance (nan = missing, inf = clear) limit
        self.lane = []         # t detected offset heading confidence
        self.command = []      # t v w
        self.camera = []       # t
        self.target = []       # t lane, on change
        self.changing = []     # t active, on change
        self.stop = []         # t stopped, on change
        self.finished = False
        self.state = None      # opening, ready, driving or stopped, as the recorder reports it
        self.still_since = None   # when the steering program last began to ask for no speed
        self.moved = False
        self.gave_up = False      # a lane change did not settle; the car never restarts by itself
        self.no_way_round = False  # a box ahead and no lane beside it that the camera is sure of
        self._log_offset = 0
        self._offset = 0
        self._tail = b''

    def feed(self, topic, m):
        if topic == 'evaluation/ground_truth':
            self.now = _stamp(m)
            p, v = m['pose']['pose'], m['twist']['twist']
            self.truth.append((self.now, p['position']['x'], p['position']['y'], _yaw(p['orientation']),
                               v['linear']['x'], v['angular']['z']))
        elif topic == 'localization/odom':
            p, v, c = m['pose']['pose'], m['twist']['twist'], m['pose']['covariance']
            self.estimate.append((_stamp(m), p['position']['x'], p['position']['y'], _yaw(p['orientation']),
                                  v['linear']['x'], v['angular']['z'], c[0], c[1], c[7], c[35]))
        elif topic == 'joint_states':
            rate = dict(zip(m['name'], m['velocity']))
            self.wheels.append((_stamp(m), rate['left_wheel_joint'], rate['right_wheel_joint']))
        elif topic == 'imu/data':
            self.gyro.append((_stamp(m), m['angular_velocity']['z']))
            if 'linear_acceleration' in m:
                self.accel.append((_stamp(m), m['linear_acceleration']['x']))
        elif topic == 'ultrasonic/range':
            self.range.append((_stamp(m), m['range'], m['max_range']))
        elif topic == 'lane_info':
            self.lane.append((_stamp(m), m['lane_detected'], m['lateral_offset'], m['heading_error'], m['confidence']))
        elif topic == 'cmd_vel':
            self.command.append((self.now, m['linear']['x'], m['angular']['z']))
            if m['linear']['x']:
                self.still_since, self.moved = None, True
            elif self.still_since is None:
                self.still_since = self.now
        elif topic == 'evaluation/camera_stamp':
            self.camera.append((_stamp(m),))
        elif topic in ('target_lane', 'lane_change_active', 'mission_stop'):
            events = {'target_lane': self.target, 'lane_change_active': self.changing, 'mission_stop': self.stop}[topic]
            if not events or events[-1][1] != m['data']:
                events.append((self.now, m['data']))
        elif topic == 'evaluation/state':
            self.state = m['state']
        elif topic == 'mission_finished':
            self.finished = self.finished or m['data']

    def read_new(self, path, limit=None):
        """Read whole lines added since the last call. Returns how many."""
        path = Path(path)
        if not path.exists():
            return 0
        block = _read_from(path, self._offset, limit)
        self._offset += len(block)
        lines = (self._tail + block).split(b'\n')
        self._tail = lines.pop()
        for line in lines:
            if line:
                row = json.loads(line)
                self.feed(row['topic'], row['message'])
        return len(lines)

    def read_log(self, path):
        """Take the reason from the car's own programs: they say when they give up or find no free lane."""
        path = Path(path)
        if self.gave_up or not path.exists():
            return
        lines, end, _ = _read_from(path, self._log_offset).rpartition(b'\n')
        self._log_offset += len(lines) + len(end)
        self.gave_up = b'Lane change failed to settle' in lines
        blocked, free = lines.rfind(b'no confident adjacent lane'), lines.rfind(b'Switching target to')
        if blocked != free:      # both are -1 when neither was said
            self.no_way_round = blocked > free

    def why_still(self):
        """(for good, reason) when the car stopped itself, or None. Short waits are part of normal driving."""
        if self.finished or self.still_since is None:
            return None
        if self.gave_up:
            return True, "the car didn't straighten out after the lane change"
        still = self.now - self.still_since
        if still < (.7 if self.moved else 3.):
            return None

        def old(rows, limit):
            return not rows or self.now - rows[-1][0] > limit
        if old(self.estimate, .3):
            return False, 'no fresh position from the wheels and gyro'
        if old(self.lane, 1.):
            return False, 'no fresh camera picture'
        if old([r for r in self.range[-20:] if r[1] is not None and not math.isnan(r[1])], .5):
            return False, 'the ToF sensor gives no reading'
        if self.no_way_round:
            return False, "there is a box ahead and the camera can't see a clear lane beside it"
        return False, "the camera can't see the lane clearly enough"

    @classmethod
    def load(cls, path):
        run = cls(2 if 'task2' in Path(path).name else 1)
        run.read_new(path)
        return run

    def status(self):
        """One plain sentence about what the robot is doing now."""
        if self.finished:
            return 'Finished. The robot believes it is past the line and has stopped.'
        if not self.estimate:
            return 'Starting. The robot stands still while the gyro offset is measured.'
        lane = {0: 'right', 1: 'left'}.get(self.target[-1][1] if self.target else 0)
        last = self.range[-1][1] if self.range else math.inf
        near = f'Box at {last:.2f} m. ' if last is not None and math.isfinite(last) else ''
        why = self.why_still()
        if why:
            place = f'at {self.truth[-1][1]:.1f} m: {why[1]}.' if self.truth else f'{why[1]}.'
            if why[0]:
                return f"Safety stop {place} It won't restart. Press End run."
            return f'Waiting {place} ' + ('If this lasts, press End run.' if self.now - self.still_since > 3 else 'It goes on by itself when that clears.')
        if self.changing and self.changing[-1][1]:
            return f'{near}Changing to the {lane} lane.'
        if self.lane and not self.lane[-1][1]:
            return 'Lane not seen in the last camera frame.'
        return f'{near}Following the {lane} lane.' if self.task == 2 else 'Following the lane.'


def _array(rows, width):
    return np.array(rows, dtype=float).reshape(-1, width)


def at(times, stamps, values):
    """Linear interpolation; outside the recorded time gives nan."""
    if not len(stamps):
        return np.full(len(times), np.nan)
    return np.interp(times, stamps, values, left=np.nan, right=np.nan)


def wheel_only_path(wheels, radius, track, start):
    """Position from the wheel sensors alone, no gyro."""
    w = _array(wheels, 3)
    if len(w) < 2:
        return np.empty((0, 4))
    dt = np.diff(w[:, 0])
    v = radius * (w[1:, 1] + w[1:, 2]) / 2
    rate = radius * (w[1:, 2] - w[1:, 1]) / track
    yaw = start[2] + np.concatenate([[0], np.cumsum(rate * dt)])
    mid = yaw[:-1] + rate * dt / 2
    x = start[0] + np.concatenate([[0], np.cumsum(v * dt * np.cos(mid))])
    y = start[1] + np.concatenate([[0], np.cumsum(v * dt * np.sin(mid))])
    return np.column_stack([w[:, 0], x, y, yaw])


def added_up(rows, times=1):
    """(t, reading added up over time), once or twice, after taking off the average of the first 50 still readings."""
    a = _array(rows, 2)
    if len(a) <= STILL:
        return np.empty(0), np.empty(0)
    dt, value = np.diff(a[:, 0], prepend=a[0, 0]), a[:, 1] - a[:STILL, 1].mean()
    value[:STILL] = 0.
    for _ in range(times):
        value = np.cumsum(value * dt)
    return a[:, 0], value


def inside_ellipse(ex, ey, pxx, pxy, pyy, k=2.0):
    det = pxx * pyy - pxy ** 2
    d2 = (pyy * ex ** 2 - 2 * pxy * ex * ey + pxx * ey ** 2) / det
    return d2 <= k ** 2, d2


def step_values(times, events, start):
    """Value of an on-change signal at each time."""
    out = np.full(len(times), float(start))
    for t, value in events:
        out[times >= t] = float(value)
    return out


def table(run, cfg=None):
    """One row per filter output, everything on the same clock."""
    cfg = cfg or robot_config()
    est, tru = _array(run.estimate, 10), _array(run.truth, 6)
    if not len(est) or not len(tru):
        return {}
    t = est[:, 0]
    start = (0.15, -0.2 if run.task == 2 else 0.0, 0.0)
    wheel = wheel_only_path(run.wheels, cfg['radius'], cfg['track'], start)
    out = dict(time_s=t)
    for i, name in enumerate(['true_x_m', 'true_y_m', 'true_yaw_rad', 'true_speed_mps'], 1):
        out[name] = at(t, tru[:, 0], tru[:, i])
    for i, name in enumerate(['est_x_m', 'est_y_m', 'est_yaw_rad', 'est_speed_mps', 'est_yaw_rate_rps'], 1):
        out[name] = est[:, i]
    out['sigma_x_m'], out['sigma_y_m'], out['cov_xy_m2'] = np.sqrt(est[:, 6]), np.sqrt(est[:, 8]), est[:, 7]
    out['wheel_only_x_m'] = at(t, wheel[:, 0], wheel[:, 1])
    out['wheel_only_y_m'] = at(t, wheel[:, 0], wheel[:, 2])
    out['wheel_only_yaw_rad'] = at(t, wheel[:, 0], wheel[:, 3])
    out['gyro_only_yaw_rad'] = at(t, *added_up(run.gyro))
    yaw = np.unwrap(tru[:, 3])
    ahead = np.diff(tru[:, 1], prepend=tru[0, 1]) * np.cos(yaw) + np.diff(tru[:, 2], prepend=tru[0, 2]) * np.sin(yaw)
    out['true_distance_m'] = at(t, tru[:, 0], np.cumsum(ahead))
    w = _array(run.wheels, 3)
    out['wheel_distance_m'] = at(t, w[:, 0], np.cumsum(cfg['radius'] * (w[:, 1] + w[:, 2]) / 2 * np.diff(w[:, 0], prepend=w[0, 0]))) if len(w) else np.full(len(t), np.nan)
    out['imu_distance_m'] = at(t, *added_up(run.accel, 2))
    inside, d2 = inside_ellipse(out['est_x_m'] - out['true_x_m'], out['est_y_m'] - out['true_y_m'],
                                est[:, 6], est[:, 7], est[:, 8])
    out['inside_2sigma'] = inside.astype(int)
    out['target_lane'] = step_values(t, run.target, 0)
    out['lane_change_active'] = step_values(t, run.changing, 0)
    out['stopped_by_mission'] = step_values(t, run.stop, 1)
    centre = np.where(out['target_lane'] == 1, 0.2, -0.2) if run.task == 2 else np.zeros(len(t))
    out['lane_centre_error_m'] = np.where(out['lane_change_active'] == 1, np.nan, out['true_y_m'] - centre)
    lane = _array(run.lane, 5)
    lane = lane[lane[:, 1] == 1]
    if len(lane):
        out['camera_offset_m'] = at(t, lane[:, 0], lane[:, 2])
        out['camera_heading_rad'] = at(t, lane[:, 0], lane[:, 3])
    rng = np.array([(a, np.nan if b is None else b) for a, b, _ in run.range], dtype=float).reshape(-1, 2)
    if len(rng):
        index = np.clip(np.searchsorted(rng[:, 0], t, side='right') - 1, 0, None)
        out['range_m'] = rng[index, 1]      # nan = missing, inf = nothing in range
    cmd = _array(run.command, 3)
    if len(cmd):
        index = np.clip(np.searchsorted(cmd[:, 0], t, side='right') - 1, 0, None)
        out['command_speed_mps'], out['command_turn_rps'] = cmd[index, 1], cmd[index, 2]
    return out


def _rms(v):
    v = np.asarray(v, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.sqrt(np.mean(v ** 2))) if len(v) else None


def measure(run, tab=None, cfg=None):
    """The numbers on the result card, apart from the pass rule and tape touches (existing scorers)."""
    cfg = cfg or robot_config()
    tab = tab if tab is not None else table(run, cfg)
    if not tab:
        return {}
    ex, ey = tab['est_x_m'] - tab['true_x_m'], tab['est_y_m'] - tab['true_y_m']
    wx, wy = tab['wheel_only_x_m'] - tab['true_x_m'], tab['wheel_only_y_m'] - tab['true_y_m']
    good = np.isfinite(ex)
    ranges = [math.nan if r[1] is None else r[1] for r in run.range]
    camera = _array(run.camera, 1)[:, 0]
    result = dict(
        lane_centre_error_rms_m=_rms(tab['lane_centre_error_m']),
        lane_centre_error_worst_m=float(np.nanmax(np.abs(tab['lane_centre_error_m']))),
        position_error_rms_m=_rms(np.hypot(ex, ey)),
        wheel_only_position_error_rms_m=_rms(np.hypot(wx, wy)),
        final_forward_error_m=float(ex[good][-1]), final_sigma_x_m=float(tab['sigma_x_m'][good][-1]),
        inside_2sigma_percent=float(100 * np.mean(tab['inside_2sigma'][good])), inside_2sigma_ideal_percent=IDEAL_INSIDE,
        camera_frames_per_s=float((len(camera) - 1) / (camera[-1] - camera[0])) if len(camera) > 1 else None,
        missing_range_percent=100 * sum(math.isnan(r) for r in ranges) / len(ranges) if ranges else None,
        holds_after_start=sum(1 for t, s in run.stop if s and t > 1.5) - (1 if run.finished else 0))
    if run.task == 2:
        import turn_distance   # here, because it uses this module too
        tru = _array(run.truth, 6)
        seen = []
        for t, active in run.changing:
            if active and len(tru):
                x = float(np.interp(t, tru[:, 0], tru[:, 1]))
                box = BOXES[min(len(seen), 1)][0]
                seen.append(box - BOX_HALF - x - cfg['front'])
        result['nose_to_box_at_lane_change_start_m'] = seen
        # Harsh shortens the range limit and delays commands by 0.1 to 0.3 s.
        late = .2 if run.range and run.range[0][2] < 1. else 0.
        result['smallest_safe_distance_at_start_m'] = turn_distance.smallest_start(
            turn_distance.drive(turn_distance.LANE['cruise_speed_mps'], late))
    return result
