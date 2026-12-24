"""Stand-in for the car's ESP32, for the laptop: Hamza's serial format and rules, on a pseudo-terminal.

Drive, Wheel and the line of readings follow firmware/rover (control.h, motion.h, rover.ino).
SpeedLoop follows the proposed speed control and is used only with speed_control:=true.
The motor is a guess: nobody has measured the real one yet.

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

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, Range

LEASE_MS, MAX_AGE_MS, COUNTS_PER_TURN = 400, 350, 454
UART = 2
UINT32 = 2**32
BYTE_S = 10 / 115200     # ten bits for each letter at 115200 baud
TICK_MS = 5


class Drive:
    """Who may drive, and for how long: control.h, struct Drive."""

    def __init__(self, epoch=1):
        self.epoch, self.fault, self.last = epoch, '', 0
        self.owner = self.client = self.seq = 0
        self.target, self.speed = [0, 0], False

    def stop(self, reason=''):
        self.owner = self.client = self.seq = 0
        self.target, self.speed = [0, 0], False
        self.epoch = (self.epoch + 1) % UINT32 or 1
        self.fault = reason or self.fault

    def expire(self, now):
        if self.owner and (now - self.last) % UINT32 >= LEASE_MS:
            self.stop('Link timeout')

    def reject(self, src):
        if src == self.owner:
            self.stop('Invalid command')
        return False

    def command(self, src, line, now, speed_control=False):
        self.expire(now)
        if line == 'GET':
            return True
        if line == 'STOP':
            self.stop()
            return True
        head = re.match(r'(ARM|RESET|DRIVE|SPEED) (\d+) (\d+)', line)
        if not head or (head[1] == 'SPEED' and not speed_control) or max(int(head[2]), int(head[3])) >= UINT32:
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
        limit = 3000 if kind == 'SPEED' else 100
        if not values or not self.seq < int(values[1]) < UINT32 or max(abs(int(values[2])), abs(int(values[3]))) > limit:
            return self.reject(src)
        self.seq, self.last = int(values[1]), now
        self.target, self.speed = [int(values[2]), int(values[3])], kind == 'SPEED'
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


class SpeedLoop:
    """The proposed speed control: speed_loop.h. Called every 5 ms, returns power in percent."""
    PER_SPEED, KP, KI, LIMIT, WINDOW = .9, .3, 2.5, 40., 20

    def __init__(self):
        self.old, self.slot, self.sum, self.speed = [0] * self.WINDOW, 0, 0., 0.

    def tick(self, goal, count):
        self.speed = (count - self.old[self.slot]) * 2 * math.pi / COUNTS_PER_TURN / (self.WINDOW * TICK_MS / 1000)
        self.old[self.slot] = count
        self.slot = (self.slot + 1) % self.WINDOW
        if not goal:
            self.sum = 0.
            return 0.
        way = math.copysign(1, goal)
        error = way * (goal - self.speed)
        more = self.sum + error * TICK_MS / 1000
        power = self.PER_SPEED * abs(goal) + self.KP * error + self.KI * more
        if not (power > self.LIMIT and error > 0) and not (power < 0 and error < 0):
            self.sum = more
        return way * max(0., min(self.LIMIT, self.PER_SPEED * abs(goal) + self.KP * error + self.KI * self.sum))


class Motor:
    """A guess: 1067 RPM at full power (the seller's figure), friction, and .12 s to reach a new speed."""

    def __init__(self, keeps_turning, starts_turning):
        self.keeps, self.starts, self.speed = keeps_turning, starts_turning, 0.

    def step(self, power, seconds):
        needed = self.keeps if abs(self.speed) > .05 else self.starts
        goal = math.copysign((abs(power) - self.keeps) / (100 - self.keeps) * 111.7, power) if abs(power) > needed else 0.
        self.speed += (goal - self.speed) * seconds / .12
        if not goal and abs(self.speed) < .05:
            self.speed = 0.


class FakeEsp(Node):
    def __init__(self):
        super().__init__('fake_esp')
        for key, value in dict(port='/tmp/fake_esp', speed_control=False, range_works=True, imu_works=True, unplugged=False,
                               keeps_turning=[3., 4.], starts_turning=[6., 8.]).items():
            self.declare_parameter(key, value)
        self.path = self.value('port')
        self.has_speed = self.value('speed_control')
        self.drive, self.seen = Drive(random.randrange(1, UINT32)), None
        self.wheels, self.loops = [Wheel(), Wheel()], [SpeedLoop(), SpeedLoop()]
        self.motors = [Motor(*pair) for pair in zip(self.value('keeps_turning'), self.value('starts_turning'))]
        self.counts, self.base, self.rpm, self.window = [0, 0], [0, 0], [0., 0.], 0
        self.range, self.imu = (None, -1, 0), (None, 0)      # value, status, time; value, time
        self.accepted, self.incoming, self.outgoing = True, b'', []
        self.ticked, self.told = None, 0.
        self.cable = None
        self.plug_in()
        self.pub = self.create_publisher(JointState, 'esp/wheel_commands', 10)
        self.create_subscription(JointState, 'esp/joint_states', self.on_wheels, 10)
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

    def on_wheels(self, msg):
        for i, joint in enumerate(('left_wheel_joint', 'right_wheel_joint')):
            self.counts[i] = round(msg.position[msg.name.index(joint)] * COUNTS_PER_TURN / (2 * math.pi))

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
        self.pub.publish(JointState(name=['left_wheel_joint', 'right_wheel_joint'], velocity=[m.speed for m in self.motors]))
        # The cable runs on real time: a slow simulator must not look like a pulled cable.
        real = time.monotonic()
        if real - self.told >= .1:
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
            good = len(text) <= 80 and all(' ' <= c <= '~' for c in text)
            self.accepted = self.drive.command(UART, text if good else 'INVALID', now, self.has_speed)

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
            power = self.loops[i].tick(self.drive.target[i] / 100 if self.drive.speed else 0., self.counts[i])
            if not self.wheels[i].tick(power if self.drive.speed else self.drive.target[i], self.counts[i], now):
                self.drive.stop(f'{name} wheel not turning')
        for wheel, motor in zip(self.wheels, self.motors):
            motor.step(wheel.applied if self.drive.owner else 0, TICK_MS / 1000)

    def readings(self, now):
        """One line, field for field as rover.ino sends it."""
        d = self.drive
        mm, status, range_at = self.range if self.value('range_works') else (None, -1, self.range[2])
        imu, imu_at = self.imu if self.value('imu_works') else (None, 0)
        row = dict(v=1, ok=self.accepted, ms=now, epoch=d.epoch, owner=d.owner, client=d.client, seq=d.seq, fault=d.fault,
                   target=[0, 0] if d.speed else d.target, pwm=[round(w.applied) for w in self.wheels], counts=self.counts,
                   rpm=[round(r, 2) for r in self.rpm], bad=[0, 0], wheel_ms=now,
                   mm=mm if now - range_at < 350 else None, range_status=status, range_ms=range_at,
                   imu=[round(v, 5) for v in imu] if imu and now - imu_at < 250 else None, imu_ms=imu_at)
        if self.has_speed:
            row['goal'] = d.target if d.speed else [0, 0]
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
        os.unlink(node.path)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
