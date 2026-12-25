"""Small tests of the real or the simulated car, from one page: http://PI-ADDRESS:8080

Start it with ./start_car.sh tests:=true. The wheels stay off until a button is pressed.
Every test is a generator that yields (forward m/s, turn rad/s) twenty times a second, so a new
one is a few lines: add it below and to TESTS.
"""
import csv
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import signal
from statistics import median
import threading
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from interfaces.msg import LaneInfo
from nav_msgs.msg import Odometry
from perception.camera_setup import draw, measure_camera
from rcl_interfaces.msg import Parameter as ParameterMsg
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, JointState, Range
from std_msgs.msg import Bool, Empty, Int8, String
import yaml

LANE = 'lane_detector_node'
CONTROL = 'lane_controller_node'
SEEN = ('lane_width_m', 'roi_top_fraction', 'black_threshold', 'max_relative_brightness',
        'camera_hfov_rad', 'camera_pitch_rad', 'camera_height_m')
ROLL_S = .2          # the wheels stop about this long after the last reading we decide on
SLOWEST = .07        # m/s, for the end of a move. The ESP32 holds this; with its first program the wheels stick
STEP_S = .05
START_M = .15        # Task 2: put the car with its wheels this far past the start line


class CarTests(Node):
    def __init__(self):
        super().__init__('car_tests_node')
        self.track = self.declare_parameter('wheel_track_m', .183).value
        self.radius = self.declare_parameter('wheel_radius_m', .04).value
        self.camera_file = self.declare_parameter('camera_file', '').value     # where a calibration is kept
        self.stop_in_front = self.declare_parameter('stop_in_front_m', .15).value
        self.folder = Path(self.declare_parameter('results', '~/car_tests').value).expanduser()
        self.folder.mkdir(parents=True, exist_ok=True)
        with open(os.path.join(get_package_share_directory('description'), 'config', 'robot_params.yaml')) as file:
            self.camera_x = yaml.safe_load(file)['sensors']['camera']['x']
        self.pose = self.lane = self.picture = self.ahead = self.jpeg = None
        self.wheels, self.speed, self.seen = [0., 0.], 0., {}       # seen: when each kind of message last came
        self.use, self.lookahead, self.asked, self.drawn, self.watched = {}, .55, 0., 0., 0.
        self.lines, self.results = [], {}
        self.test = self.name = self.rows = None
        self.power = ['', '']       # % of each motor, if the car tells
        self.told = 0.
        self.hand, self.hand_at = (0., 0.), 0.         # the drive pad: what is held down, and since when
        self.following, self.follow_command = False, (0., 0.)
        self.orders, self.lock = [], threading.Lock()
        self.bridge = CvBridge()
        self.detector, self.controller = AsyncParameterClient(self, LANE), AsyncParameterClient(self, CONTROL)
        self.out = self.create_publisher(Twist, 'cmd_vel', 10)
        self.change_at = list(self.declare_parameter('change_lane_at_m', [1.0, 4.6]).value)      # Task 2, from the start line
        self.box_at = self.declare_parameter('change_lane_before_box_m', 0.).value      # above 0: change when the distance sensor sees a box this near
        self.two_lanes, self.boxes_near = False, 0
        self.lane_wanted = self.create_publisher(Int8, 'target_lane', 10)     # 0 right, 1 left
        self.hold = self.create_publisher(Bool, 'mission_stop', 10)
        self.wheels_on = self.create_publisher(Empty, 'esp/wheels_on', 10)
        self.create_subscription(String, 'esp/stopped', self.on_trouble, 10)
        self.create_subscription(Odometry, 'localization/odom', self.on_pose, 10)
        self.create_subscription(JointState, 'joint_states', self.on_wheels, 10)
        self.create_subscription(LaneInfo, 'lane_info', self.on_lane, 10)
        self.create_subscription(Range, 'ultrasonic/range', self.on_range, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', self.on_picture, qos_profile_sensor_data)
        self.create_subscription(Twist, 'lane_controller/cmd_vel', self.on_follow, 10)
        self.create_timer(STEP_S, self.step)
        self.say('Ready. Nothing moves until you press something')

    # ---- what the car says
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def fresh(self, kind, seconds=.5):
        return self.now() - self.seen.get(kind, -1e9) < seconds

    def on_trouble(self, msg):
        self.finish(f'The wheels switched off: {msg.data}. Press a button to go on', False)

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose, self.speed = (p.x, p.y, 2 * math.atan2(q.z, q.w)), msg.twist.twist.linear.x
        self.seen['wheels'] = self.now()

    def on_wheels(self, msg):
        self.wheels = [msg.position[msg.name.index(f'{side}_wheel_joint')] * self.radius for side in ('left', 'right')]
        if msg.effort:
            self.power = [round(msg.effort[msg.name.index(f'{side}_wheel_joint')]) for side in ('left', 'right')]

    def on_lane(self, msg):
        self.lane = msg
        if msg.lane_detected:
            self.seen['lane'] = self.now()

    def on_range(self, msg):
        self.ahead = msg.range
        if math.isfinite(msg.range):      # far away it misses the box every other time: a miss says nothing
            self.boxes_near = self.boxes_near + 1 if msg.range <= self.box_at else 0
            self.seen['box'] = self.now()
        self.seen['range'] = self.now()

    def on_follow(self, msg):
        self.follow_command = msg.linear.x, msg.angular.z

    def on_picture(self, msg):
        self.picture = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.seen['camera'] = self.now()
        now = time.monotonic()
        if len(self.use) == len(SEEN) and now - self.drawn > .15 and now - self.watched < 1:     # nobody looks: no drawing
            self.drawn = time.monotonic()
            shown = draw(self.picture.copy(), self.lane, self.use)
            self.jpeg = cv2.imencode('.jpg', shown, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()

    def ask_settings(self):
        """The lane programs start a moment later than this one, so ask until they answer."""
        if len(self.use) == len(SEEN) or time.monotonic() - self.asked < 1 or not self.detector.services_are_ready():
            return
        self.asked = time.monotonic()

        def got(answer):
            values = [Parameter.from_parameter_msg(ParameterMsg(name=n, value=v)).value for n, v in zip(SEEN, answer.result().values)]
            self.use = {n: v for n, v in zip(SEEN, values) if v is not None}
        self.detector.get_parameters(list(SEEN)).add_done_callback(got)
        if self.controller.services_are_ready():
            self.controller.get_parameters(['camera_lookahead_m']).add_done_callback(
                lambda a: setattr(self, 'lookahead', a.result().values[0].double_value))

    # ---- running a test
    def say(self, text):
        line = f'{datetime.now():%H:%M:%S}  {text}'
        self.lines = (self.lines + [line])[-200:]
        self.get_logger().info(text)
        with open(self.folder / 'log.txt', 'a', encoding='utf-8') as file:
            file.write(line + '\n')

    def order(self, name, amount=None):
        """Called by the page's threads."""
        with self.lock:
            self.orders.append((name, amount))

    def begin(self, name, amount):
        if name == 'stop':
            if self.test:
                self.finish(f'Let go. {self.each_wheel()}' if self.name == 'pad' else 'STOPPED by you')
            return
        if name == 'pad':
            self.hand, self.hand_at = amount, time.monotonic()
            if self.test:
                return
            if amount[0] > .02 and self.blocked():      # say it once, not at every press
                if time.monotonic() - self.told > 3:
                    self.told = time.monotonic()
                    self.say(self.in_front())
                return
        if self.test:
            self.say(f'Still busy with {self.name}. Press STOP first')
            return
        kind, first, _ = TESTS[name]
        needs = [w for w in {'wheels': ('wheels',), 'lane': ('wheels', 'camera'), 'camera': ('camera',)}[kind] if not self.fresh(w)]
        if needs:
            self.say(f'Not started: nothing comes from the {" and the ".join(needs)}')
            return
        self.start_wheels, self.rows, self.name = self.wheels[:], [], name
        self.old_wheels, self.path = self.wheels[:], (0., 0., 0.)
        self.test = getattr(self, name)(*([] if first is None else [amount if amount is not None else first]))
        self.began, self.needs_wheels = self.now(), kind != 'camera'
        self.wheels_on.publish(Empty())

    def blocked(self):
        return self.fresh('range') and self.ahead < self.stop_in_front

    def in_front(self):
        return f'STOPPED: something is {100 * self.ahead:.0f} cm in front of the distance sensor. Backwards and turns still work'

    def finish(self, text, passed=None):
        if self.name and self.test:
            self.results[self.name] = passed
            if self.rows and self.name != 'pad':
                with open(self.folder / f'{datetime.now():%m%d_%H%M%S}_{self.name}.csv', 'w', newline='') as file:
                    writer = csv.writer(file)
                    writer.writerow('power_l power_r t want_v want_w left_m right_m speed x y yaw lane offset heading front'.split())
                    writer.writerows(self.rows)
        self.test, self.following = None, False
        self.out.publish(Twist())
        self.say(text)

    def step(self):
        self.ask_settings()
        with self.lock:
            orders, self.orders = self.orders, []
        for name, amount in orders:
            self.begin(name, amount)
        command = Twist()
        if self.test:
            if self.needs_wheels and not self.fresh('wheels'):
                self.finish('STOPPED: no more readings from the wheels. Read the red lines in the terminal')
                return
            try:
                command.linear.x, command.angular.z = map(float, next(self.test))
            except StopIteration as end:
                self.finish(*end.value)
                return
            if command.linear.x > .02 and self.blocked():
                self.told = time.monotonic()
                self.finish(self.in_front())
                return
            lane = self.lane if self.lane and self.lane.lane_detected else None
            self.rows.append([*self.power] + [round(v, 4) for v in (self.now() - self.began, command.linear.x, command.angular.z, *self.wheels, self.speed,
                                                    *self.pose)] + ([1, round(lane.lateral_offset, 4), round(lane.heading_error, 4)] if lane else [0, '', ''])
                             + [self.ahead] if self.pose else [])
        self.hold.publish(Bool(data=not self.following))
        self.out.publish(command)

    # ---- pieces the tests are made of
    def moved(self):
        """(m forward, m to the left, rad turned left, not wrapped) since the test began, from the wheel counts alone."""
        left, right = (now - old for now, old in zip(self.wheels, self.old_wheels))
        x, y, turned = self.path
        middle = turned + (right - left) / self.track / 2
        self.path = (x + (left + right) / 2 * math.cos(middle), y + (left + right) / 2 * math.sin(middle), turned + (right - left) / self.track)
        self.old_wheels = self.wheels[:]
        return self.path

    def wait(self, seconds):
        until = self.now() + seconds
        while self.now() < until:
            yield 0., 0.

    def each_wheel(self):
        return '  '.join(f'{side} wheel {100 * (now - was):+.1f} cm' for side, now, was in zip(('left', 'right'), self.wheels, self.start_wheels))

    def where(self):
        """(cm to the lane's middle, degrees to its direction), both + to the left, at the axle. None without a lane."""
        seen, until = [], self.now() + 1.5
        while len(seen) < 12 and self.now() < until:
            if self.fresh('lane', .2) and self.lane.confidence >= .4 and (not seen or seen[-1] is not self.lane):
                seen.append(self.lane)
            yield 0., 0.
        if len(seen) < 6:
            return None
        turn = median(m.heading_error for m in seen)
        return 100 * (median(m.lateral_offset for m in seen) - self.lookahead * math.sin(turn)), math.degrees(turn)

    # ---- the tests
    def pad(self):
        while time.monotonic() - self.hand_at < .5:
            yield self.hand
        return f'Drive pad let go. {self.each_wheel()}', None

    def distance(self, cm):
        cm = max(-300., min(300., float(cm)))
        for _ in range(3):       # the wheels roll on a little, so a short second move lands on the target
            forward, _, _ = self.moved()
            way = math.copysign(1, cm / 100 - forward)
            until = self.now() + abs(cm / 100 - forward) / .1 + 4
            while self.now() < until:
                forward, left, turned = self.moved()
                still = way * (cm / 100 - forward)
                if still <= max(SLOWEST, abs(self.speed)) * ROLL_S:
                    break
                yield way * max(SLOWEST, min(.25, 1.2 * still)), max(-.5, min(.5, -1.5 * turned - 4 * way * left))      # back to its line
            yield from self.wait(.8)
            forward, left, turned = self.moved()
            if abs(cm / 100 - forward) <= .02:
                break
        good = abs(100 * forward - cm) <= 3 and abs(left) <= .03 and abs(turned) <= math.radians(5)
        return (f'{"GOOD" if good else "NOT GOOD"}: asked {cm:+.0f} cm, wheels say {100 * forward:+.1f} cm, {100 * left:+.1f} cm to the left, '
                f'turned {math.degrees(turned):+.1f} deg. {self.each_wheel()}. Check with a tape measure', good)

    def _turn(self, degrees, wheels):
        """wheels: how the left and the right wheel turn, each -1, 0 or 1."""
        goal, way = math.radians(min(360., abs(degrees))), math.copysign(1, wheels[1] - wheels[0])
        arm = self.track / (abs(wheels[0]) + abs(wheels[1]))         # m of wheel for each rad
        began, turned = self.moved()[2], 0.
        for _ in range(3):
            side = math.copysign(1, goal - turned)       # the second, short move may have to go back
            until, rate, old = self.now() + abs(goal - turned) * arm / .1 + 4, 0., turned
            while self.now() < until:
                turned = way * (self.moved()[2] - began)
                rate, old = rate + .4 * (abs(turned - old) / STEP_S - rate), turned
                still = side * (goal - turned)
                if still <= max(SLOWEST / arm, rate) * ROLL_S:
                    break
                speed = side * max(SLOWEST, min(.22, 1.2 * still * arm))
                left, right = (speed * w for w in wheels)
                yield (left + right) / 2, (right - left) / self.track
            yield from self.wait(.8)
            turned = way * (self.moved()[2] - began)
            if abs(goal - turned) <= math.radians(4):
                break
        good = abs(turned - goal) <= math.radians(6)
        return (f'{"GOOD" if good else "NOT GOOD"}: asked {degrees:.0f} deg, wheels say {math.degrees(turned):.0f} deg. {self.each_wheel()}', good)

    def spin_left(self, degrees):
        return (yield from self._turn(degrees, (-1, 1)))

    def spin_right(self, degrees):
        return (yield from self._turn(degrees, (1, -1)))

    def forward_left(self, degrees):
        return (yield from self._turn(degrees, (0, 1)))

    def forward_right(self, degrees):
        return (yield from self._turn(degrees, (1, 0)))

    def back_left(self, degrees):
        return (yield from self._turn(degrees, (-1, 0)))

    def back_right(self, degrees):
        return (yield from self._turn(degrees, (0, -1)))

    def calibrate(self):
        """The car stands straight in the middle of the lane."""
        pictures, last, until = [], None, self.now() + 5
        while len(pictures) < 10 and self.now() < until:
            if self.picture is not last:
                last = self.picture
                pictures.append(last.copy())
            yield 0., 0.
        if len(self.use) < len(SEEN) or not pictures:
            return 'The camera or the lane detector is not ready yet. Try again', False
        try:
            got = measure_camera(pictures, self.use['camera_hfov_rad'], self.use['camera_height_m'], self.camera_x, self.use['lane_width_m'],
                                 self.use['black_threshold'], self.use['max_relative_brightness'])
        except ValueError as why:
            return f'NOT CALIBRATED. {why}', False
        new = {LANE: dict(camera_pitch_rad=round(got['tilt'], 4), roi_top_fraction=round(got['roi_top'], 3)),
               CONTROL: dict(camera_lookahead_m=round(got['lookahead'], 3))}
        for client, name in ((self.detector, LANE), (self.controller, CONTROL)):
            client.set_parameters([Parameter(k, value=v) for k, v in new[name].items()])
        self.use.update(new[LANE])
        self.lookahead = got['lookahead']
        if self.camera_file:
            with open(self.camera_file, 'w') as file:
                file.write('# Written by the camera calibration. Made again each time the body or the camera has moved.\n')
                yaml.safe_dump({k: {'ros__parameters': v} for k, v in new.items()}, file)
        yield from self.wait(.6)
        place = yield from self.where()
        text = f'CALIBRATED: camera looks {math.degrees(got["tilt"]):.1f} deg down, lens {100 * got["height"]:.0f} cm high by the tapes. '
        return (text + (f'{self.describe(place)}. Does that match what you see?' if place else 'But no lane is found now'), place is not None)

    @staticmethod
    def describe(place):
        """In words: where the car is in the lane."""
        cm, deg = place
        return f'The car is {abs(cm):.1f} cm {"right" if cm > 0 else "left"} of the middle and points {abs(deg):.1f} deg to the {"right" if deg > 0 else "left"}'

    def correct(self, cm):
        """Put the car crooked in the lane first. It straightens on the spot, then drives back to the middle."""
        before = yield from self.where()
        if not before:
            return 'NOT STARTED: no lane in the picture. Both tapes must be visible', False
        self.say(f'Before: {self.describe(before)}')
        if abs(before[1]) > 8:       # the lane controller only takes small angles
            yield from self._turn(abs(before[1]), (-1, 1) if before[1] > 0 else (1, -1))
        return (yield from self.follow(cm, before))

    def two_lanes_test(self, cm):
        """Task 2. The car starts in the middle of the right lane and changes lane when the distance
        sensor sees a box, or at change_lane_at_m if change_lane_before_box_m is 0."""
        return (yield from self.follow(cm, changes=self.change_at))

    def follow(self, cm, before=None, changes=()):
        goal, travelled, last, lost = min(1300., float(cm)) / 100, 0., self.pose, self.now()
        changes, lane, width = list(changes), 0, self.use.get('lane_width_m', .4)
        if bool(changes) != self.two_lanes:
            self.two_lanes = bool(changes)
            self.detector.set_parameters([Parameter('two_lanes', value=self.two_lanes)])
            yield from self.wait(.5)
        by_box = self.two_lanes and self.box_at > 0.
        if by_box and not (self.fresh('range') and not math.isnan(self.ahead)):
            return 'NOT STARTED: the distance sensor gives no readings, so the car would not see the box', False
        self.boxes_near = 0
        ready = 0.      # after a change, the next box counts only once this one is passed
        if changes:
            self.lane_wanted.publish(Int8(data=0))
        beside = 0.
        before = before or (yield from self.where())
        if not before:
            return 'NOT STARTED: no lane in the picture. Both tapes must be visible', False
        self.follow_command, self.following, until, inside = (0., 0.), True, self.now() + goal / .1 + 5, self.now()
        self.boxes_near = 0     # what the sensor saw before the start is not a box
        while travelled < goal and self.now() < until:
            travelled += math.hypot(self.pose[0] - last[0], self.pose[1] - last[1])
            last = self.pose
            lost = self.now() if self.fresh('lane') else lost
            if self.now() - lost > 1.:       # 1 s at 40 cm/s is 40 cm without seeing the road
                return f'STOPPED: the lane was gone, after {100 * travelled:.0f} cm', False
            # In the middle of its lane and straight, it sees only what stands in that lane. Not by distance: the wheels count too little
            if not self.fresh('lane', .2) or travelled < ready or abs(beside + lane * width) > .1 or abs(self.lane.heading_error) > .26:
                self.boxes_near = 0
            near = by_box and self.boxes_near >= 1 and self.fresh('box', .3)
            if changes and (near if by_box else travelled + START_M >= changes[0]):
                changes.pop(0)
                lane, ready = 1 - lane, travelled + .5
                self.lane_wanted.publish(Int8(data=lane))
                if by_box:
                    self.say(f'Box {100 * self.ahead:.0f} cm ahead')
                self.say(f'{100 * travelled:.0f} cm driven: changing to the {"left" if lane else "right"} lane')
            if self.fresh('lane', .2):
                new = self.lane.lateral_offset - self.lookahead * math.sin(self.lane.heading_error)
                # With two lanes a reading can be about the other one, so count on from the last. The left lane is at -width.
                beside = new + width * round((beside - new) / width) if self.two_lanes else new
                inside = self.now() if (-.2 - width if self.two_lanes else -.2) < beside < .2 else inside      # its middle is on the outer tape
                # Only a reading can say so. A moment without one is the 'lost' above
                if self.now() - inside > .6:
                    return f'STOPPED: the car left the lane, after {100 * travelled:.0f} cm', False
            yield self.follow_command
        self.following = False
        yield from self.wait(1.)
        after = yield from self.where()
        if after and self.two_lanes:
            after = after[0] - 100 * width * round(after[0] / (100 * width)), after[1]
        if not after:
            return f'Drove {100 * travelled:.0f} cm, but there is no lane in the picture now', False
        there = not self.two_lanes or abs(beside + lane * width) < width / 2     # counted from the start, so the wrong lane is no pass
        good = there and travelled >= .95 * goal and abs(after[0]) <= 3 and abs(after[1]) <= 5
        if not there:
            return f'NOT GOOD: drove {100 * travelled:.0f} cm and ended in the wrong lane, {-100 * beside:.0f} cm left of the right lane', False
        return f'{"GOOD" if good else "NOT GOOD"}: drove {100 * travelled:.0f} cm. {self.describe(after)} (began {abs(before[0]):.1f} cm and {abs(before[1]):.1f} deg off)', good

    def state(self):
        return dict(busy=self.name if self.test else '', lines=self.lines[-14:], results=self.results,
                    live={k: self.fresh(k, 1.) for k in ('wheels', 'camera', 'lane', 'range')},
                    wheels=[round(100 * w, 1) for w in self.wheels], speed=round(100 * self.speed),
                    front=round(100 * self.ahead) if self.ahead is not None and math.isfinite(self.ahead) else None)


# name: what it needs, its usual amount, the words on its button
TESTS = {
    'pad': ('wheels', None, ''),
    'distance': ('wheels', 50, 'Drive'),
    'spin_left': ('wheels', 90, 'Left, on the spot'), 'spin_right': ('wheels', 90, 'Right, on the spot'),
    'forward_left': ('wheels', 90, 'Forward to the left'), 'forward_right': ('wheels', 90, 'Forward to the right'),
    'back_left': ('wheels', 90, 'Back on the left wheel'), 'back_right': ('wheels', 90, 'Back on the right wheel'),
    'calibrate': ('camera', None, 'Calibrate the camera'),
    'correct': ('lane', 100, 'Correct yourself'), 'follow': ('lane', 200, 'Follow the lane'),
    'two_lanes_test': ('lane', 300, 'Two lanes (Task 2)')}


PAGE = """<!doctype html><meta name=viewport content="width=device-width,initial-scale=1"><title>Car tests</title><style>
:root{color-scheme:light dark}body{font:16px system-ui;margin:0 auto;max-width:1100px;padding:12px}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(330px,1fr));gap:18px}img{width:100%;min-height:200px;background:#8883;border-radius:8px}
h2{font-size:16px;margin:14px 0 6px}button{font:inherit;padding:10px 12px;margin:3px;border-radius:8px;border:1px solid #8888;cursor:pointer;touch-action:none}
input{font:inherit;width:64px;padding:8px}#stop{background:#c62828;color:#fff;font-weight:700;width:100%;padding:16px;margin:0 0 10px;position:sticky;top:6px;z-index:1}
#pad{display:grid;grid-template-columns:repeat(3,1fr);max-width:330px}.good::after{content:" \\2713";color:#2e7d32}.bad::after{content:" \\2717";color:#c62828}
pre{white-space:pre-wrap;font-size:13px;background:#8882;padding:10px;border-radius:8px;min-height:120px}small{opacity:.75}</style>
<button id=stop onclick="go('stop')">STOP (space bar)</button><main><section><img src=/live alt="No picture yet"><p id=live></p><pre id=log></pre></section><section>
<h2>Drive by hand <small>hold a button, or W A S D</small></h2><div id=pad></div><label>Speed <input id=speed type=number value=25 min=15 max=60> cm/s</label>
<h2>1. Distance</h2><input id=cm type=number value=50> cm <button data-t=distance onclick="go('distance',+cm.value)">Forward</button><button onclick="go('distance',-cm.value)">Back</button>
<h2>2. Turns</h2><input id=deg type=number value=90> degrees<br><span id=turns></span>
<h2>3. Lane</h2><small>Put the car straight, in the middle of the lane, then calibrate. After that, move it by hand and let it correct itself.</small><br>
<button data-t=calibrate onclick="go('calibrate')">Calibrate the camera</button><br><input id=lane type=number value=100> cm
<button data-t=correct onclick="go('correct',+lane.value)">Correct yourself</button><button data-t=follow onclick="go('follow',+lane.value)">Follow the lane</button>
</section></main><script>
const T=TESTS_HERE,$=q=>document.querySelector(q)
const go=(name,amount=null)=>fetch('/do',{method:'POST',headers:{'X-Car':'1'},body:JSON.stringify({name,amount})}).catch(()=>{})
for(const t of ['spin_left','spin_right','forward_left','forward_right','back_left','back_right']){let b=document.createElement('button');b.textContent=T[t];b.dataset.t=t;b.onclick=()=>go(t,+deg.value);turns.append(b)}
const K={q:['\\u2196',.6,.6],w:['\\u2191 W',1,0],e:['\\u2197',.6,-.6],a:['\\u21ba A',0,1],x:['',0,0],d:['\\u21bb D',0,-1],z:['\\u2199',-.6,-.6],s:['\\u2193 S',-1,0],c:['\\u2198',-.6,.6]}
let held=null,hold=k=>{if(held===k)return;held=k;send()},drop=()=>{if(held){held=null;go('stop')}}
function send(){if(!held)return;let v=Math.min(60,Math.max(15,+speed.value))/100;go('pad',[K[held][1]*v,K[held][2]*v/.0915])}setInterval(send,150)
for(const k in K){let b=document.createElement('button');b.textContent=K[k][0];if(k=='x')b.style.visibility='hidden';b.onpointerdown=()=>hold(k);b.onpointerup=b.onpointerleave=b.onpointercancel=()=>held===k&&drop();pad.append(b)}
// the key's place, not its letter: works with Caps Lock and an Arabic keyboard too
const key=e=>e.code.slice(3).toLowerCase()
onkeydown=e=>{if(e.ctrlKey||e.metaKey)return;if(e.code=='Space'){e.preventDefault();held=null;go('stop')}else if(e.code.startsWith('Key')&&K[key(e)]&&key(e)!='x'){e.preventDefault();hold(key(e))}}
onkeyup=e=>{if(e.code.startsWith('Key')&&key(e)===held)drop()};onblur=drop
setInterval(async()=>{try{let s=await(await fetch('/state')).json();log.textContent=s.lines.slice().reverse().join('\\n')
live.textContent=(s.busy?'Running: '+s.busy+'.  ':'')+Object.entries(s.live).map(([k,v])=>(v?'\\u2713 ':'\\u2717 ')+k).join('   ')+`   Wheels ${s.wheels.join(' / ')} cm`+(s.front?`   In front ${s.front} cm`:'')
document.querySelectorAll('[data-t]').forEach(b=>{let r=s.results[b.dataset.t];b.className=r===true?'good':r===false?'bad':''})}catch{live.textContent='No contact with the car program'}},400)
</script>"""


class Page(BaseHTTPRequestHandler):
    car = None

    def reply(self, kind, body, code=200):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == '/state':
            self.reply('application/json', json.dumps(self.car.state()).encode())
        elif self.path == '/live':
            self.live()
        else:
            words = json.dumps({name: test[2] for name, test in TESTS.items()})
            self.reply('text/html; charset=utf-8', PAGE.replace('TESTS_HERE', words).encode())

    def do_POST(self):
        """Only our own page and pi/test.py send the X-Car header; another website can't."""
        try:
            order = json.loads(self.rfile.read(min(500, int(self.headers['Content-Length']))))
            name, amount = order['name'], order.get('amount')
            if name == 'pad':
                v, w = map(float, amount)
                amount = max(-.6, min(.6, v)), max(-7., min(7., w))
            elif amount is not None:
                amount = float(amount)
            good = 'X-Car' in self.headers and (name in TESTS or name == 'stop') and (
                amount is None or name == 'pad' and all(map(math.isfinite, amount)) or name != 'pad' and math.isfinite(amount))
        except (ValueError, KeyError, TypeError):
            good = False
        if good:
            self.car.order(name, amount)
        self.reply('text/plain', b'ok' if good else b'not understood', 200 if good else 400)

    def live(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=F')
        self.end_headers()
        sent = None
        try:
            while True:
                self.car.watched = time.monotonic()
                if self.car.jpeg is not sent:
                    sent = self.car.jpeg
                    self.wfile.write(b'--F\r\nContent-Type: image/jpeg\r\n\r\n' + sent + b'\r\n')
                time.sleep(.05)
        except OSError:
            pass

    def log_message(self, *_):
        pass


def main(args=None):
    closing = []
    signal.signal(signal.SIGINT, lambda *_: closing.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = Page.car = CarTests()
    port = node.declare_parameter('page_port', 8080).value
    server = ThreadingHTTPServer(('0.0.0.0', port), Page)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'Open http://localhost:{port} (VS Code forwards it by itself), or http://PI-ADDRESS:{port}')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not closing:
            executor.spin_once(timeout_sec=.1)
    finally:
        node.out.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
