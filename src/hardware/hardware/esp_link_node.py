"""The one program that talks to the car's ESP32: wheel speeds out, sensor readings in.

It takes control once, at the first wheel command that is not zero. After any fault it stays
stopped until it is started again: nothing in here can switch the wheels back on by itself.
"""
import math
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Empty, String

from hardware.pi_link import RoverError, RoverLink

LINE_S = .03          # one line of readings needs this long on the cable: about 330 letters at 115200 baud
SEND_EVERY_S = .02    # the ESP stops the wheels .4 s after the last command it could read. Often, because the cable loses some
RANGE_FRESH_MS = 350  # the ESP's own limit for a distance reading


def distance(data, clear_statuses, min_range):
    """Metres; inf when the sensor works and sees nothing; nan when the reading cannot be used."""
    if data['mm'] is not None:
        return max(min_range, data['mm'] / 1000)
    age = (data['ms'] - data['range_ms']) % 2**32
    return math.inf if data['range_status'] in clear_statuses and age < RANGE_FRESH_MS else math.nan


class WheelPower:
    """Speed to whole-percent power for one wheel, corrected from its encoder.

    It follows where the wheel should be by now, not only how fast it turns. So a wheel that starts
    late catches up, and both wheels cover the distance they were told to. Tuned on motors fitted to
    the floor drives of 24 Dec 2026, which need about half power to start and then shoot off.
    """

    MOST_BEHIND = 2.      # rad: a wheel that was held is not made to catch up more than this

    def __init__(self, start, friction, speed_gain, place_gain, trim_gain, limit):
        self.start, self.friction, self.speed_gain, self.place_gain, self.trim_gain, self.limit = start, friction, speed_gain, place_gain, trim_gain, limit
        self.way, self.place, self.trim = 0, 0., 0.

    def percent(self, goal, speed, place, dt):
        """goal and speed in rad/s, place in rad: where the wheel is now. dt: seconds since the last call."""
        way = (goal > 0) - (goal < 0)
        if way != self.way:
            self.way, self.place, self.trim = way, place, 0.
        if not way:
            return 0
        self.place += goal * dt
        behind = max(-self.MOST_BEHIND, min(self.MOST_BEHIND, self.place - place))
        self.place = place + behind
        self.trim = max(-self.limit / 2, min(self.limit / 2, self.trim + self.trim_gain * behind * dt))
        power = way * (self.speed_gain * (goal - speed) + self.place_gain * behind + self.trim)
        power += self.friction if abs(speed) > .5 else self.start      # a standing wheel sticks harder
        return way * round(max(0., min(self.limit, power)))      # too fast: let it roll, never drive against it


def within(speeds, limit=2000.):
    """Slow both wheels alike when one is over the ESP's limit: the car keeps its curve and keeps driving."""
    share = min(1., limit / max(1., *map(abs, speeds)))
    return [speed * share for speed in speeds]


def gently(goals, asked, step):
    """Speed up by at most step (0: no limit), so a motor never runs out of power. Slowing down is never held back.

    Both wheels are held back alike. Each on its own would cancel the steering until the car is at full speed.
    """
    fastest = max(map(abs, goals))
    share = min(1., (max(map(abs, asked)) + step) / fastest) if step and fastest else 1.
    return [goal * share for goal in goals]


def easier(ease, asked, speeds, dt=.05):
    """Share of the speed to ask for: less while a wheel is far behind, so the whole car slows and still goes where it steers.

    The two motors share their power. Pushing the wheel that is behind harder starves the other one.
    """
    behind = max((1 - s / a for a, s in zip(asked, speeds) if abs(a) > 1.), default=0.)
    return max(.6, ease - 1.6 * dt) if behind > .4 else min(1., ease + .6 * dt)


class Rover(RoverLink):
    """Asks again, quickly, when the cable damages the one line that switches the wheels on."""

    def _wait(self, test, seconds):
        return super()._wait(test, .12 if seconds <= 1 else seconds)      # it answers 20 times a second; a longer wait holds up the readings

    def enable(self):
        """One quick try. The answer to the try before may have come late."""
        if not (self.client and self.data and self._mine(self.data)):
            super().enable()

    def _order(self, *words):
        """The ESP32 ignores a lower number than its last. If the cable turned 123 into 923, go on from 923."""
        data = self.latest()
        if self._mine(data):
            self.seq = max(self.seq, data['seq'])
        super()._order(*words)


class EspLinkNode(Node):
    def __init__(self):
        super().__init__('esp_link_node')
        defaults = dict(port='', left_wheel_joint='left_wheel_joint', right_wheel_joint='right_wheel_joint',
                        counts_per_turn=454., min_range_m=.04, max_range_m=2., clear_range_statuses=[2, 4], imu_yaw_sign=1.,
                        command_timeout_sec=.3, give_up_sec=1., use_distance=True,
                        swap_sides=False, grip=[1., 1.], speed_up=0., ease_off=False, start_power=[58., 58.], friction_power=[42., 42.], speed_gain=4.5, place_gain=4., trim_gain=4., max_power=100.,
                        hold_left=[42., 7., 25., 20.], hold_right=[42., 7., 25., 20.])
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        self.joints = [self.cfg['left_wheel_joint'], self.cfg['right_wheel_joint']]
        self.simulated = self.get_parameter('use_sim_time').value
        self.rover = self.connect()
        self.wheels = [WheelPower(start, friction, *[self.cfg[k] for k in ('speed_gain', 'place_gain', 'trim_gain', 'max_power')])
                       for start, friction in zip(self.cfg['start_power'], self.cfg['friction_power'])]
        self.data = None                # the newest line already published
        self.speeds, self.places, self.read_at = [0., 0.], [0., 0.], 0.
        self.garbled = []               # when the ESP32 refused a damaged command
        self.goal, self.goal_at, self.asked = (0., 0.), -math.inf, (0., 0.)
        self.ease, self.refused, self.cuts = 1., 0, []
        self.enabled, self.stopped, self.sent_at = False, False, 0.
        self.started = self.warned = time.monotonic()
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.range_pub = self.create_publisher(Range, 'ultrasonic/range', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.trouble = self.create_publisher(String, 'esp/stopped', 10)
        self.create_subscription(Empty, 'esp/wheels_on', self.on_wheels_on, 10)
        self.create_subscription(JointState, 'wheel_commands', self.on_command, 10)
        # Safety must not depend on ROS time, which can jump or stand still.
        self.create_timer(.01, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def connect(self):
        # The stand-in starts together with this program, so its port may appear a moment later.
        give_up = time.monotonic() + (10 if self.simulated else 0)
        while True:
            try:
                return Rover(self.cfg['port'])
            except OSError as error:
                if time.monotonic() >= give_up:
                    raise SystemExit(f"Cannot open the ESP32 on {self.cfg['port']}. Is the cable in? ({error})")
            time.sleep(.1)

    def command_clock(self):
        """Seconds for the age of a command. On the car it cannot jump; in simulation it pauses with the simulator."""
        return self.get_clock().now().nanoseconds * 1e-9 if self.simulated else time.monotonic()

    def on_command(self, msg):
        try:
            goal = [float(msg.velocity[msg.name.index(joint)]) for joint in self.joints]
        except (ValueError, IndexError):
            return
        if all(map(math.isfinite, goal)):      # a bad command is not a command: the old one goes stale
            self.goal, self.goal_at = goal, self.command_clock()

    def step(self):
        data, at = self.rover.data, self.rover.at
        now = time.monotonic()
        if data is not None and data is not self.data:
            self.publish(data, at)
        if now - max(at, self.warned) > 3:
            self.warned = now
            self.get_logger().warning(f"No readings from the ESP32 on {self.cfg['port']}")
        if self.stopped:
            return
        try:
            self.drive(now)
        except (RoverError, OSError) as error:   # OSError: the cable was pulled
            if str(error) == 'Invalid command' and self.start_again(now):
                return
            self.cuts = [t for t in self.cuts if now - t < 10] + [now]
            if (str(error) == 'Link timeout' or 'not turning' in str(error)) and self.enabled and len(self.cuts) < 4:
                self.enabled = False    # take control again, if someone still wants to drive
                self.get_logger().warning(f"The ESP32 stopped the wheels ({error}). Trying again. Damaged lines so far: {(data or {}).get('damaged')}")
                return
            self.stopped = True
            self.trouble.publish(String(data=str(error)))
            self.get_logger().error(f'STOPPED: {error}. Start the program again to drive')
            try:
                self.rover.stop()
            except OSError:
                pass

    def drive(self, now):
        waited = self.command_clock() - self.goal_at
        if not self.enabled:
            if any(self.goal) and waited <= self.cfg['command_timeout_sec']:
                if self.rover.holds_speed():
                    for wheel, gains in enumerate(self.sides([self.cfg['hold_left'], self.cfg['hold_right']])):
                        self.rover.gains(wheel, *gains)
                try:
                    self.rover.enable()
                except RoverError:      # let the readings through, then ask again
                    self.refused += 1
                    if self.refused > 25:
                        raise
                    return
                self.refused = 0
                self.enabled, self.goal_at, self.asked = True, self.command_clock(), (0., 0.)
                self.get_logger().info('Driving')
            return
        if waited > self.cfg['give_up_sec']:
            raise RoverError('No wheel commands')
        if now - self.sent_at < SEND_EVERY_S:
            self.rover.latest()     # raises when the readings are old
            return
        dt, self.sent_at = min(.1, now - self.sent_at), now
        goal = self.goal if waited <= self.cfg['command_timeout_sec'] else (0., 0.)
        if self.cfg['ease_off']:
            self.ease = easier(self.ease, self.asked, self.speeds, dt)
            goal = [g * self.ease for g in goal]
        goal = self.asked = gently(goal, self.asked, self.cfg['speed_up'] * dt)
        if self.rover.holds_speed():
            # A tyre that slips has to turn more for the same ground. Only here and in publish: the rest of the car sees ground.
            self.rover.speed(*self.sides(within([g / grip * abs(self.cfg['counts_per_turn']) / (2 * math.pi) for g, grip in zip(goal, self.cfg['grip'])])))
            return
        # The first program on the ESP32 only takes percent, so the Pi has to correct the speed, ten times a second.
        age = min(.3, now - self.read_at)
        self.rover.drive(*self.sides([w.percent(g, s, p + s * age, dt) for w, g, s, p in
                                      zip(self.wheels, goal, self.speeds, self.places)]))

    def sides(self, pair):
        """[left, right] as the ESP32 calls them. On our car its left is the right wheel."""
        return pair[::-1] if self.cfg['swap_sides'] else pair

    def on_wheels_on(self, _):
        """Someone pressed a button on the test page: a stop before that is over."""
        if self.stopped:
            self.stopped, self.enabled, self.garbled = False, False, []
            self.get_logger().info('Wheels may drive again')

    def start_again(self, now):
        """One damaged letter on the cable stops the wheels. Go on, unless it keeps happening."""
        self.garbled = [t for t in self.garbled if now - t < 10] + [now]
        if len(self.garbled) > 20:
            return False
        self.get_logger().warning('A command arrived damaged and the ESP32 stopped the wheels. Going on')
        self.enabled = False        # drive() takes control again
        return True

    def publish(self, data, at):
        cfg, old = self.cfg, self.data
        # A minus sign was for the first program on the ESP32. The one that holds speed counts forward as plus.
        per_turn = abs(cfg['counts_per_turn']) if 'damaged' in data else cfg['counts_per_turn']
        turn, counts = [2 * math.pi / per_turn * grip for grip in self.cfg['grip']], self.sides(data['counts'])
        sent = self.get_clock().now().nanoseconds * 1e-9 - (time.monotonic() - at) - LINE_S

        def stamp(key):
            age = (data['ms'] - data[key]) % 2**32 / 1000
            return Time(nanoseconds=int(max(0., sent - age) * 1e9)).to_msg()

        if old is None or 0 < (data['wheel_ms'] - old['wheel_ms']) % 2**32 < 2**31:
            if old is not None:     # from counts, so nothing is lost when a line is
                dt = (data['wheel_ms'] - old['wheel_ms']) % 2**32 / 1000
                self.speeds = [(a - b) * t / dt for a, b, t in zip(counts, self.sides(old['counts']), turn)]
            self.places, self.read_at = [c * t for c, t in zip(counts, turn)], at - LINE_S
            joints = JointState(name=self.joints, position=self.places, velocity=self.speeds,
                                effort=[float(p) for p in self.sides(data['pwm'])])      # effort: the motor's power, %
            joints.header.stamp = stamp('wheel_ms')
            self.joint_pub.publish(joints)

        reading = Range(radiation_type=Range.INFRARED, field_of_view=math.radians(27),
                        min_range=cfg['min_range_m'], max_range=cfg['max_range_m'],
                        range=distance(data, cfg['clear_range_statuses'], cfg['min_range_m']) if cfg['use_distance'] else math.inf)
        reading.header.stamp = stamp('range_ms' if cfg['use_distance'] else 'wheel_ms')
        reading.header.frame_id = 'ultrasonic_link'
        self.range_pub.publish(reading)

        if data['imu'] is not None:
            ax, ay, az, _, gx, gy, gz = data['imu']
            imu = Imu()
            imu.header.stamp, imu.header.frame_id = stamp('imu_ms'), 'imu_link'
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = map(float, (ax, ay, az))
            imu.angular_velocity.x, imu.angular_velocity.y = float(gx), float(gy)
            imu.angular_velocity.z = cfg['imu_yaw_sign'] * gz
            imu.orientation_covariance[0] = -1.     # no absolute direction from this sensor
            for i in (0, 4, 8):
                imu.angular_velocity_covariance[i] = 1e-6
            self.imu_pub.publish(imu)
        self.data = data


def main(args=None):
    # Ctrl+C only sets a flag, so the wheels are always told to stop before closing.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    signal.signal(signal.SIGTERM, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = EspLinkNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not closing:
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.rover.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
