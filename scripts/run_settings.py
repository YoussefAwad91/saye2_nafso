"""The settings a person can change for one run. Nothing here edits a source file.

Each run gets its own small ROS parameter file on top of src/gazebo/config/sim_params.yaml.
After the run, `confirm` compares it with the values the car's programs reported.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
NORMAL = yaml.safe_load((ROOT / 'src/gazebo/config/sim_params.yaml').read_text())
NOISE = {'Clean': ('false', 'Perfect sensors and motors.'),
         'Normal': ('true', 'Small sensor errors, like the real car on a good day.'),
         'New noise': ('sensors', 'Normal, plus errors on the wheels, the gyro and the camera picture. The car passes both tasks with this.'),
         'Harsh': ('harsh', 'Adds slipping wheels, unequal motors, late commands and a slow camera. The car passes, but sometimes with less than 1 cm to the tape.')}

CORRIDOR = yaml.safe_load((ROOT / 'src/gazebo/config/corridor_params.yaml').read_text())
TAPE = [part['lane_detector_node']['ros__parameters']['black_threshold'] for part in (NORMAL, CORRIDOR)]
FLOORS = {'Plain': ('plain', f'Light grey floor. Grey {TAPE[0]} and darker counts as tape.'),
          'Corridor': ('corridor', f'Looks like the real corridor. Its floor is dark, so the tape limit is {TAPE[1]} here, not {TAPE[0]}. The car passed both tasks here, up to Harsh.')}


@dataclass(frozen=True)
class Setting:
    node: str
    key: str
    name: str
    unit: str
    low: float
    high: float
    step: float
    effect: str
    group: str
    tasks: tuple = (1, 2)
    noise: tuple = ('Clean', 'Normal', 'New noise', 'Harsh')
    scale: float = 1.       # shown value = scale x the value the program uses
    whole: bool = False

    @property
    def id(self):
        return f'{self.node}.{self.key}'

    @property
    def normal(self):
        if self.key == 'seed':
            return 21
        return round(NORMAL[self.node]['ros__parameters'][self.key] * self.scale, 9)

    def used(self, task, noise):
        """Empty when the setting acts in this kind of run, otherwise why it does not."""
        if task not in self.tasks:
            return 'Not used in Task 1, which has no boxes.'
        if noise not in self.noise:
            return {'Harsh': 'Harsh fixes this at 15%.', 'New noise': 'New noise sets this itself.'}.get(noise, 'Not used in Clean.')
        return ''

    def read(self, text):
        """Typed text -> (value, message). The message is empty when the value is allowed."""
        try:
            value = float(text.strip().replace(',', '.'))
        except ValueError:
            value = math.nan
        if not math.isfinite(value):
            return None, f'Type a number, for example {self.normal:g}.'
        if value < self.low or value > self.high:
            return None, f"{value:g} is too {'low' if value < self.low else 'high'}. Use {self.low:g} to {self.high:g}."
        if self.whole and value != int(value):
            return None, 'Use a whole number.'
        return (int(value) if self.whole else value), ''


LANE, NOISY, ERRORS = 'lane_controller_node', ('Normal', 'New noise', 'Harsh'), 'Sensor errors'
SETTINGS = [
    Setting(LANE, 'cruise_speed_mps', 'Car speed', 'm/s', .15, .5, .05,
            'Higher: finishes sooner. At 0.4 it still passed Task 2 on Normal. Lower: calmer.', 'Main'),
    Setting(LANE, 'lateral_gain', 'Pull to the lane centre', 'strength', .5, 8, .5,
            'Higher: returns to the middle faster, but may weave. Lower: gentler, drifts further.', 'Main'),
    Setting('obstacle_detector_node', 'detection_range_m', 'Notices a box from', 'm', .5, 2.0, .1,
            'Higher: starts turning earlier. In Harsh the sensor itself stops at 0.7 to 0.8 m. Lower: turns later and passes closer, or hits it.', 'Main', (2,)),
    Setting(LANE, 'obstacle_clearance_shift_m', 'Sideways move around a box', 'm', .25, .4, .01,
            'Higher: more room to the box, less to the outer tape. Lower: the opposite.', 'Main', (2,)),
    Setting(LANE, 'heading_gain', 'Pull to point straight', 'strength', .5, 8, .5,
            'Higher: straightens up sooner. Lower: swings more before it settles.', 'Driving'),
    Setting(LANE, 'max_lane_follow_angular_speed_rps', 'Fastest turn in the lane', 'rad/s', .05, .5, .05,
            'Higher: allows sharper corrections. Lower: smoother, but slower to correct.', 'Driving'),
    Setting(LANE, 'max_angular_speed_rps', 'Fastest turn around a box', 'rad/s', .15, .8, .05,
            'Higher: can swerve more sharply. Lower: wider swerve, passes closer to the box.', 'Driving', (2,)),
    Setting(LANE, 'lane_change_heading_gain', 'Pull to the swerve path', 'strength', 2, 10, .5,
            'Higher: follows the planned swerve more tightly. Lower: cuts the curve.', 'Driving', (2,)),
    Setting(LANE, 'lane_change_length_m', 'Length of the swerve', 'm', 1.7, 2.5, .1,
            'Higher: settles into the new lane over a longer distance. Lower: settles sooner, but at 1.7 it came within 0.4 cm of the outer tape.', 'Driving', (2,)),
    Setting('sensor_noise_adapter', 'seed', 'Random pattern', 'number', 0, 99999, 1,
            'The same number repeats the same errors. Another number gives different ones.', ERRORS, noise=NOISY, whole=True),
    Setting('sensor_noise_adapter', 'encoder_cpr', 'Wheel sensor detail', 'counts per turn', 50, 2000, 50,
            'Higher: measures wheel turning more finely. Lower: position jumps in bigger steps.', ERRORS, noise=NOISY),
    Setting('sensor_noise_adapter', 'wheel_calibration_error', 'Wheel size error', '%', 0, 3, .1,
            'Higher: the car misjudges how far it has driven. Lower: distance is more accurate.', ERRORS, noise=('Normal', 'Harsh'), scale=100),
    Setting('sensor_noise_adapter', 'gyro_noise_std', 'Gyro shake', 'rad/s', 0, .02, .001,
            'Higher: the turning measurement jitters more. Lower: it is steadier.', ERRORS, noise=('Normal', 'Harsh')),
    Setting('sensor_noise_adapter', 'gyro_bias_std', 'Gyro offset', 'rad/s', 0, .02, .001,
            'Higher: the gyro is off by more, until the car measures it at the start. Lower: less to correct.', ERRORS, noise=NOISY),
    Setting('ultrasonic_sim_adapter', 'relative_noise_std', 'ToF distance error', '% of distance', 0, 20, 1,
            'Higher: distance to a box jumps around more. Lower: it is steadier.', ERRORS, (2,), NOISY, 100),
    Setting('ultrasonic_sim_adapter', 'minimum_noise_std_m', 'Smallest ToF error', 'm', 0, .05, .005,
            'Higher: readings jitter even close to a box. Lower: close readings are steadier.', ERRORS, (2,), NOISY),
    Setting('ultrasonic_sim_adapter', 'invalid_probability', 'Missing ToF readings', '%', 0, 50, 1,
            'Higher: more often no reading for 0.3 s, and then the car waits. One missing reading is ignored.', ERRORS, noise=('Normal', 'New noise'), scale=100)]
BY_ID = {s.id: s for s in SETTINGS}


def clash(values):
    """Two allowed values that the controller refuses together -> (setting id, message)."""
    lane, box = f'{LANE}.max_lane_follow_angular_speed_rps', f'{LANE}.max_angular_speed_rps'
    if values.get(lane, BY_ID[lane].normal) > values.get(box, BY_ID[box].normal):
        return lane, f'Must not be above "{BY_ID[box].name}" ({values.get(box, BY_ID[box].normal):g}).'
    return None


def save(path, task, noise, changed, floor='Plain'):
    Path(path).write_text(json.dumps(dict(task=task, noise=noise, changed=changed, floor=floor), indent=2))


def load(path):
    """Read a saved set and check it again, because the file may have been edited by hand."""
    data = json.loads(Path(path).read_text())
    data.setdefault('floor', 'Plain')      # sets saved before there was a choice
    if data.get('task') not in (1, 2) or data.get('noise') not in NOISE or data['floor'] not in FLOORS or not isinstance(data.get('changed'), dict):
        raise ValueError('This file is not a saved set of settings.')
    for name, value in data['changed'].items():
        if name not in BY_ID:
            raise ValueError(f'This file has a setting the window does not know: {name}')
        problem = BY_ID[name].read(str(value))[1]
        if problem:
            raise ValueError(f'{BY_ID[name].name}: {problem}')
    return data


def ros_parameters(changed):
    """The run's own parameter file. The seed goes to the launch file instead."""
    out = {}
    for name, value in changed.items():
        s = BY_ID[name]
        if s.key != 'seed':
            out.setdefault(s.node, {'ros__parameters': {}})['ros__parameters'][s.key] = round(value / s.scale, 9)
    return out


def confirm(changed, reported):
    """[(setting, asked, value the running program reported or None, same)]"""
    rows = []
    for name, value in changed.items():
        s = BY_ID[name]
        got = reported.get('/' + s.node, {}).get(s.key)
        got = None if got is None else round(got * s.scale, 9)
        rows.append((s, value, got, got is not None and math.isclose(got, value, rel_tol=1e-6, abs_tol=1e-9)))
    return rows
