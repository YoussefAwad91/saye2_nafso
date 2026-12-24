"""The one program that talks to the car's ESP32: wheel speeds out, sensor readings in.

It takes control once, at the first wheel command that is not zero. After any fault it stays
stopped until it is started again: nothing in here can switch the wheels back on by itself.
"""
import math
import os
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, Range

from hardware.pi_link import RoverError, RoverLink

LINE_S = .03          # one line of readings needs this long on the cable: about 330 letters at 115200 baud
SEND_EVERY_S = .05    # the ESP stops the wheels .4 s after the last command
RANGE_FRESH_MS = 350  # the ESP's own limit for a distance reading


def distance(data, clear_statuses, min_range):
    """Metres; inf when the sensor works and sees nothing; nan when the reading cannot be used."""
    if data['mm'] is not None:
        return max(min_range, data['mm'] / 1000)
    age = (data['ms'] - data['range_ms']) % 2**32
    return math.inf if data['range_status'] in clear_statuses and age < RANGE_FRESH_MS else math.nan


class CarLink(RoverLink):
    """Hamza's link, plus the SPEED command proposed for his firmware."""

    def speed(self, left, right):
        """Wheel speeds in rad/s."""
        d = self.latest()
        if not self._mine(d):
            raise RoverError(d['fault'] or 'Drive is not enabled')
        self.seq += 1
        self._send('SPEED', d['epoch'], d['ms'], self.client, self.seq, round(left * 100), round(right * 100))


class WheelPower:
    """Speed to whole-percent power for one wheel, for firmware without speed control.

    One percent is about 1.1 rad/s, a fifth of our driving speed. So the part lost by rounding
    is carried to the next command, and the average power comes out right.
    """

    def __init__(self, per_speed, gain, start, limit):
        self.per_speed, self.gain, self.start, self.limit = per_speed, gain, start, limit
        self.trim = self.carry = 0.

    def learn(self, goal, speed, dt):
        if goal:
            self.trim = max(-self.limit, min(self.limit, self.trim + self.gain * (goal - speed) * dt))

    def percent(self, goal, speed):
        if not goal:
            self.carry = 0.       # the trim stays: friction is the same after a short stop
            return 0
        way = math.copysign(1, goal)
        wanted = way * (self.per_speed * goal + self.trim)
        if abs(speed) < .5:       # a standing wheel needs a stronger push to break loose
            wanted = max(wanted, self.start)
        wanted = max(0., min(self.limit, wanted))
        out = round(wanted + self.carry)
        self.carry += wanted - out
        return int(way * max(0, out))


class EspLinkNode(Node):
    def __init__(self):
        super().__init__('esp_link_node')
        defaults = dict(port='', left_wheel_joint='left_wheel_joint', right_wheel_joint='right_wheel_joint',
                        counts_per_turn=454., min_range_m=.04, max_range_m=2., clear_range_statuses=[2, 4], imu_yaw_sign=1.,
                        command_timeout_sec=.3, give_up_sec=1.,
                        power_per_speed=.9, power_trim_gain=1.2, start_power=10., max_power=40.)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        self.joints = [self.cfg['left_wheel_joint'], self.cfg['right_wheel_joint']]
        self.simulated = self.get_parameter('use_sim_time').value
        give_up = time.monotonic() + 5
        while not os.path.exists(self.cfg['port']) and time.monotonic() < give_up:
            time.sleep(.1)              # the stand-in, or a board just plugged in, may still be starting
        self.rover = CarLink(self.cfg['port'])
        self.wheels = [WheelPower(*[self.cfg[k] for k in ('power_per_speed', 'power_trim_gain', 'start_power', 'max_power')])
                       for _ in range(2)]
        self.data = None                # the newest line already published
        self.speeds = [0., 0.]
        self.goal, self.goal_at = (0., 0.), -math.inf
        self.enabled, self.stopped, self.sent_at = False, False, 0.
        self.started = self.warned = time.monotonic()
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.range_pub = self.create_publisher(Range, 'ultrasonic/range', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.create_subscription(JointState, 'wheel_commands', self.on_command, 10)
        # Safety must not depend on ROS time, which can jump or stand still.
        self.create_timer(.01, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))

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
            self.stopped = True
            self.get_logger().error(f'STOPPED: {error}. Start the program again to drive')
            try:
                self.rover.stop()
            except OSError:
                pass

    def drive(self, now):
        waited = self.command_clock() - self.goal_at
        if not self.enabled:
            if any(self.goal) and waited <= self.cfg['command_timeout_sec']:
                self.rover.enable()
                self.enabled, self.goal_at = True, self.command_clock()
                self.get_logger().info('Driving: the ESP32 speed loop' if 'goal' in self.rover.latest() else
                                       'Driving: whole-percent power, this firmware has no speed control')
            return
        if waited > self.cfg['give_up_sec']:
            raise RoverError('No wheel commands')
        if now - self.sent_at < SEND_EVERY_S:
            self.rover.latest()     # raises when the readings are old
            return
        self.sent_at = now
        goal = self.goal if waited <= self.cfg['command_timeout_sec'] else (0., 0.)
        if 'goal' in self.rover.latest():
            self.rover.speed(*goal)
        else:
            self.rover.drive(*[w.percent(g, s) for w, g, s in zip(self.wheels, goal, self.speeds)])

    def publish(self, data, at):
        cfg, old = self.cfg, self.data
        turn = 2 * math.pi / cfg['counts_per_turn']
        sent = self.get_clock().now().nanoseconds * 1e-9 - (time.monotonic() - at) - LINE_S

        def stamp(key):
            age = (data['ms'] - data[key]) % 2**32 / 1000
            return Time(nanoseconds=int(max(0., sent - age) * 1e9)).to_msg()

        if old is None or 0 < (data['wheel_ms'] - old['wheel_ms']) % 2**32 < 2**31:
            if old is not None:     # from counts, so nothing is lost when a line is
                dt = (data['wheel_ms'] - old['wheel_ms']) % 2**32 / 1000
                self.speeds = [(a - b) * turn / dt for a, b in zip(data['counts'], old['counts'])]
                for wheel, goal, speed in zip(self.wheels, self.goal, self.speeds):
                    wheel.learn(goal if self.enabled else 0., speed, dt)
            joints = JointState(name=self.joints, position=[c * turn for c in data['counts']], velocity=self.speeds)
            joints.header.stamp = stamp('wheel_ms')
            self.joint_pub.publish(joints)

        reading = Range(radiation_type=Range.INFRARED, field_of_view=math.radians(27),
                        min_range=cfg['min_range_m'], max_range=cfg['max_range_m'],
                        range=distance(data, cfg['clear_range_statuses'], cfg['min_range_m']))
        reading.header.stamp, reading.header.frame_id = stamp('range_ms'), 'ultrasonic_link'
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
