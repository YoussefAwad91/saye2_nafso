"""Stand-in for the car's ESP32, for the laptop: Hamza's serial format and rules, on a pseudo-terminal.

Drive, Wheel and the line of readings follow firmware/rover (control.h, motion.h, rover.ino).
The motors follow the first drives of the real car, and like there, about 1 command in 200 arrives damaged.

Try the stop rules while it runs:
    ros2 param set /fake_esp unplugged true
    ros2 param set /fake_esp range_works false
"""
import json
import math
import os
import pty
import random
import re
import signal
import time
import tty

from hardware.esp_link_node import WheelPower
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, Range

LEASE_MS, MAX_AGE_MS, COUNTS_PER_TURN = 400, 350, 454
PHONE, UART = 1, 2
UINT32 = 2**32
BYTE_S = 10 / 115200     # ten bits for each letter at 115200 baud
TICK_MS = 5


class Drive:
    """Who may drive, and for how long: control.h, struct Drive."""

    def __init__(self, epoch=1):
        self.epoch, self.fault, self.last = epoch, '', 0
        self.by_speed, self.gains = False, [(42., 7., 25., 20.)] * 2
        self.owner = self.client = self.seq = 0
        self.target = [0, 0]

    def stop(self, reason=''):
        self.owner = self.client = self.seq = 0
        self.target = [0, 0]
        self.epoch = (self.epoch + 1) % UINT32 or 1
        self.fault = reason or self.fault

    def expire(self, now):
        if self.owner and (now - self.last) % UINT32 >= LEASE_MS:
            self.stop('Link timeout')

    def reject(self, src):
        if src == self.owner == PHONE:      # a damaged line from the Pi is ignored; the lease stops the wheels if no good one follows
            self.stop('Invalid command')
        return False

    def command(self, src, line, now):
        self.expire(now)
        if line == 'GET':
            return True
        if line == 'STOP':
            self.stop()
            return True
        head = re.match(r'(ARM|RESET|DRIVE|SPEED|GAINS) (\d+) (\d+)', line)
        if not head or max(int(head[2]), int(head[3])) >= UINT32:
            return self.reject(src)
        kind, rest = head[1], line[head.end():]
        if int(head[2]) != self.epoch or (now - int(head[3])) % UINT32 > MAX_AGE_MS:
            return False
        if kind == 'RESET':
            if rest or self.owner:
                return self.reject(src)
            self.fault = ''
            self.stop()
            return True
        if kind == 'GAINS':
            values = re.fullmatch(r' ([01]) (\d+) (\d+) (\d+) (\d+)', rest)
            if self.owner or not values or max(map(int, values.groups()[1:])) > 1000:
                return self.reject(src)
            self.gains[int(values[1])] = tuple(int(v) / 10 for v in values.groups()[1:])
            return True
        client = re.match(r' (\d+)', rest)
        if not client or not 0 < int(client[1]) < UINT32:
            return self.reject(src)
        rest = rest[client.end():]
        if kind == 'ARM':
            if rest or self.fault or self.owner:
                return self.reject(src)
            self.stop()
            self.owner, self.client, self.last = src, int(client[1]), now
            return True
        if src != self.owner or int(client[1]) != self.client:
            return False
        values = re.fullmatch(r' (\d+) (-?\d+) (-?\d+)', rest)
        if not values or not self.seq < int(values[1]) < UINT32 or max(abs(int(values[2])), abs(int(values[3]))) > (2000 if kind == 'SPEED' else 100):
            return self.reject(src)
        self.by_speed, self.seq, self.last = kind == 'SPEED', int(values[1]), now
        self.target = [int(values[2]), int(values[3])]
        return True


class Wheel:
    """Power ramp, wait before reversing, and the blocked-wheel check: control.h, struct Wheel."""

    def __init__(self):
        self.applied = self.previous_sign = self.previous = self.progress_count = 0
        self.quiet_since = self.off_since = self.progress_at = 0

    def tick(self, target, count, now):
        if count != self.previous:
            self.previous, self.quiet_since = count, now
        sign = (target > 0) - (target < 0)
        if not target or (self.applied and sign != self.previous_sign):
            if self.applied:
                self.off_since = now
            self.applied = 0
            return True
        if not self.applied:
            if self.previous_sign and sign != self.previous_sign and (now - self.off_since < 300 or now - self.quiet_since < 150):
                return True
            self.previous_sign, self.progress_at, self.progress_count = sign, now, count
        if abs(count - self.progress_count) >= 2:
            self.progress_count, self.progress_at = count, now
        if now - self.progress_at >= (400 if abs(self.applied) >= 40 else 1000):
            return False
        self.applied += max(-4, min(4, target - self.applied))
        return True


class Holder:
    """Holds one wheel's speed, 200 times a second: control.h, struct Holder. The rule itself is WheelPower."""

    def __init__(self):
        self.past, self.at, self.rule = [0] * 4, 0, WheelPower(0., 0., 0., 0., 0., 100.)

    def percent(self, goal, count, gains):
        rad = 2 * math.pi / COUNTS_PER_TURN
        speed = (count - self.past[self.at]) * rad / .02
        self.past[self.at], self.at = count, (self.at + 1) % 4
        friction, self.rule.speed_gain, self.rule.place_gain, self.rule.trim_gain = gains
        self.rule.start = self.rule.friction = friction
        return self.rule.percent(goal * rad, speed, count * rad, .005)


class Motor:
    """Fitted to the real car on the floor, 24 Dec 2026: 35 % does nothing, 50 % barely starts a wheel,
    and .5 s at 100 % rolls 60 to 70 cm. Friction is higher standing than moving, and changes along the way.
    """

    TOP, PUSH = 111.7, 122.      # rad/s: 1067 RPM, the seller's figure; rad/s2 at 100 %

    def __init__(self, moving, standing, seed=0):
        self.moving, self.standing, self.speed = moving, standing, 0.
        self.random, self.rough, self.turned, self.next = random.Random(seed), 1., 0., 0.

    def step(self, power, seconds):
        if self.turned >= self.next:
            self.rough, self.next = self.random.uniform(.88, 1.12), self.turned + 1.5
        push = self.PUSH * (power / 100 - (self.speed / self.TOP if power else 0.))
        friction = self.rough * (self.moving + (self.standing - self.moving) * math.exp(-(self.speed / 3.5)**2))
        way = math.copysign(1, self.speed if abs(self.speed) > .02 else push)
        if abs(self.speed) <= .02 and abs(push) <= friction:
            self.speed = 0.
            return
        speed = self.speed + (push - way * friction) * seconds
        self.speed = 0. if self.speed * speed < 0 and abs(push) <= friction else speed
        self.turned += abs(self.speed) * seconds


class FakeEsp(Node):
    def __init__(self):
        super().__init__('fake_esp')
        for key, value in dict(port='/tmp/fake_esp', range_works=True, imu_works=True, unplugged=False,
                               friction_moving=[42., 46.], friction_standing=[61., 66.], garbled=.005, seed=1, holds_speed=True,
                               swapped=False, grip=[1., 1.], cover_left=[0., 0.], cover_right=[0., 0.], counts_per_turn=float(COUNTS_PER_TURN)).items():
            self.declare_parameter(key, value)
        self.path = self.value('port')
        self.drive, self.seen = Drive(random.randrange(1, UINT32)), None
        self.wheels, self.holders, self.damaged = [Wheel(), Wheel()], [Holder(), Holder()], 0
        self.motors = [Motor(*pair, seed=self.value('seed') + i) for i, pair in enumerate(zip(self.value('friction_moving'), self.value('friction_standing')))]
        self.damage = random.Random(self.value('seed'))
        self.counts, self.base, self.rpm, self.window = [0, 0], [0, 0], [0., 0.], 0
        self.range, self.imu = (None, -1, 0), (None, 0)      # value, status, time; value, time
        self.accepted, self.incoming, self.outgoing = True, b'', []
        self.ticked, self.told, self.angles = None, 0., [0., 0.]
        self.joints = ['left_wheel_joint', 'right_wheel_joint'][::-1 if self.value('swapped') else 1]     # as wired on the car
        self.cable = None
        self.plug_in()
        self.pub = self.create_publisher(JointState, 'esp/wheel_commands', 10)
        self.create_subscription(Imu, 'esp/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Range, 'esp/ultrasonic', self.on_range, qos_profile_sensor_data)
        self.create_timer(.01, self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def value(self, name):
        return self.get_parameter(name).value

    def plug_in(self):
        self.cable = pty.openpty()
        tty.setraw(self.cable[1])
        os.set_blocking(self.cable[0], False)
        if os.path.islink(self.path):
            os.unlink(self.path)
        os.symlink(os.ttyname(self.cable[1]), self.path)

    def unplug(self):
        for end in self.cable:
            os.close(end)
        self.cable, self.incoming, self.outgoing = None, b'', []

    def millis(self, stamp=None):
        """The ESP's own steady clock, now or at a reading. Behind the simulated car it is simulated time."""
        now = self.get_clock().now().nanoseconds * 1e-9
        age = now - (stamp.sec + stamp.nanosec * 1e-9) if stamp else 0.
        own = now if self.get_parameter('use_sim_time').value else time.monotonic()
        return (int((own - age) * 1000) + 50000) % UINT32

    def on_imu(self, msg):
        a, g = msg.linear_acceleration, msg.angular_velocity
        self.imu = [a.x, a.y, a.z, 30., g.x, g.y, g.z], self.millis(msg.header.stamp)

    def on_range(self, msg):
        at = self.millis(msg.header.stamp)
        if at - self.range[2] < 95:      # the real sensor measures ten times a second
            return
        if math.isfinite(msg.range):
            self.range = round(msg.range * 1000), 0, at
        else:
            self.range = None, 1 if math.isnan(msg.range) else 2, at      # too noisy, or too little light back

    def cover(self, side):
        """Ground a side covers for what its encoder counts: grip, or another value between cover_left (or _right) every 20 cm."""
        least, most = self.value('cover_right' if side else 'cover_left')
        if most <= 0.:
            return self.value('grip')[side]
        part = int(max(0., sum(self.angles) / 2 * .04) / .2)
        return random.Random(1000 * self.value('seed') + 2 * part + side).uniform(least, most)

    def step(self):
        now = self.millis()
        if self.value('unplugged') != (self.cable is None):
            self.unplug() if self.cable else self.plug_in()
        if self.ticked is None or not 0 <= now - self.ticked < 1000:
            self.ticked = now
        while now - self.ticked >= TICK_MS:
            self.ticked += TICK_MS
            self.control(self.ticked)
        self.read(now)     # after the loop has caught up, so no command is newer than its clock
        # A slipping tyre covers less ground than its encoder counts.
        self.pub.publish(JointState(name=self.joints, velocity=[m.speed * self.cover(i) for i, m in enumerate(self.motors)]))
        # The cable runs on real time: a slow simulator must not look like a pulled cable.
        real = time.monotonic()
        if real - self.told >= (.05 if self.value('holds_speed') else .1):
            self.told = real
            line = self.readings(now)
            self.outgoing.append((real + len(line) * BYTE_S, line))
        while self.cable and self.outgoing and self.outgoing[0][0] <= real:
            try:
                os.write(self.cable[0], self.outgoing.pop(0)[1])
            except BlockingIOError:
                pass       # nobody is reading

    def read(self, now):
        try:
            self.incoming += os.read(self.cable[0], 4096) if self.cable else b''
        except BlockingIOError:
            return
        *lines, self.incoming = self.incoming.split(b'\n')
        for line in lines:
            text = line.decode('latin-1')
            good = len(text) <= 80 and all(' ' <= c <= '~' for c in text) and self.damage.random() >= self.value('garbled')
            self.accepted = good and self.drive.command(UART, text, now)
            self.damaged += not self.accepted

    def control(self, now):
        """One pass of the ESP's 5 ms loop, and the motors behind it."""
        self.drive.expire(now)
        if self.seen != self.drive.epoch:
            for wheel in self.wheels:
                wheel.applied, wheel.off_since = 0, now
            self.seen = self.drive.epoch
        if now - self.window >= 100:
            self.rpm = [60000 * (a - b) / (COUNTS_PER_TURN * (now - self.window)) for a, b in zip(self.counts, self.base)]
            self.base, self.window = self.counts[:], now
        for i, name in enumerate(('Left', 'Right')):
            held = self.holders[i].percent(self.drive.target[i] if self.drive.by_speed else 0, self.counts[i], self.drive.gains[i])
            if not self.wheels[i].tick(held if self.drive.by_speed else self.drive.target[i], self.counts[i], now):
                self.drive.stop(f'{name} wheel not turning')
        for wheel, motor in zip(self.wheels, self.motors):
            motor.step(wheel.applied if self.drive.owner else 0, TICK_MS / 1000)
        # The encoders sit on the motors, so they need no simulator. Without one, the wheels just turn in the air.
        self.angles = [a + m.speed * TICK_MS / 1000 for a, m in zip(self.angles, self.motors)]
        per_turn = COUNTS_PER_TURN if self.value('holds_speed') else self.value('counts_per_turn')
        self.counts = [round(a * per_turn / (2 * math.pi)) for a in self.angles]

    def readings(self, now):
        """One line, field for field as rover.ino sends it."""
        d = self.drive
        mm, status, range_at = self.range if self.value('range_works') else (None, -1, self.range[2])
        imu, imu_at = self.imu if self.value('imu_works') else (None, 0)
        row = dict(v=1, ok=self.accepted, ms=now, epoch=d.epoch, owner=d.owner, client=d.client, seq=d.seq, fault=d.fault,
                   target=d.target, pwm=[w.applied for w in self.wheels], counts=self.counts,
                   rpm=[round(r, 2) for r in self.rpm], bad=[0, 0], wheel_ms=now,
                   mm=mm if now - range_at < 350 else None, range_status=status, range_ms=range_at,
                   imu=[round(v, 5) for v in imu] if imu and now - imu_at < 250 else None, imu_ms=imu_at)
        if self.value('holds_speed'):
            row['damaged'] = [0, self.damaged]
        return (json.dumps(row, separators=(',', ':')) + '\n').encode()


def main(args=None):
    closing = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: closing.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = FakeEsp()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not closing:
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
