"""The real link program against the fake ESP32 over a pseudo-terminal, without Gazebo."""
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from hardware.esp_link_node import EspLinkNode
from hardware.fake_esp import FakeEsp

NAMES = ['left_wheel_joint', 'right_wheel_joint']


class Bench:
    """Both programs, wheels that turn as told, and a hand that sends wheel commands."""

    def __init__(self, port, speed_control):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=95)
        self.command, self.closing, self.sent_at = None, False, 0.
        self.angles, self.turned_at = [0., 0.], time.monotonic()
        rclpy.init(domain_id=95)        # the two programs use the usual, shared context
        settings = [Parameter('port', value=port), Parameter('speed_control', value=speed_control)]
        self.esp = self.build(FakeEsp, settings)
        self.thread = threading.Thread(target=self.spin_esp)
        self.thread.start()
        self.link = self.build(EspLinkNode, settings[:1])
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.link)

    @staticmethod
    def build(kind, settings):
        """The program itself, with its settings given here instead of on the command line."""
        start = rclpy.node.Node.__init__
        rclpy.node.Node.__init__ = lambda node, name: start(node, name, parameter_overrides=settings)
        try:
            return kind()
        finally:
            rclpy.node.Node.__init__ = start

    def spin_esp(self):
        executor = SingleThreadedExecutor()
        executor.add_node(self.esp)
        while not self.closing:
            executor.spin_once(timeout_sec=.02)
            now = time.monotonic()
            self.angles = [a + m.speed * (now - self.turned_at) for a, m in zip(self.angles, self.esp.motors)]
            self.turned_at = now
            self.esp.on_wheels(JointState(name=NAMES, position=self.angles))

    def run(self, seconds, until=lambda: False):
        start = time.monotonic()
        while time.monotonic() - start < seconds and not until():
            if self.command and time.monotonic() - self.sent_at > .05:
                self.sent_at = time.monotonic()
                self.link.on_command(JointState(name=NAMES, velocity=self.command))
            self.executor.spin_once(timeout_sec=.01)
        return time.monotonic() - start

    def speeds(self):
        return [m.speed for m in self.esp.motors]

    def driving(self):
        self.command = [5.9, 5.0]
        self.run(4)
        assert self.speeds() == pytest.approx([5.9, 5.0], abs=.6)

    def power_off(self):
        return not self.esp.drive.owner or self.esp.drive.target == [0, 0]

    def stays_off(self):
        self.command = [5.9, 5.9]
        self.run(1.5)
        assert self.link.stopped and not self.esp.drive.owner and max(map(abs, self.speeds())) < .05

    def close(self):
        self.closing = True
        self.thread.join()
        self.link.rover.close()
        self.link.destroy_node()
        self.esp.destroy_node()
        rclpy.shutdown()
        rclpy.shutdown(context=self.context)


@pytest.fixture(params=[False, True], ids=['power', 'speed'])
def bench(request, tmp_path):
    bench = Bench(str(tmp_path / 'esp'), request.param)
    yield bench
    bench.close()


def test_commands_stop_and_the_car_stays_stopped(bench):
    bench.run(.5)
    assert not bench.esp.drive.owner           # readings alone never take control
    bench.command = [0., 0.]
    bench.run(.3)
    assert not bench.esp.drive.owner           # nor does a zero command
    bench.driving()
    bench.command = None
    assert bench.run(1, bench.power_off) < .5
    bench.run(1)
    bench.stays_off()


def test_pulled_cable(bench):
    bench.driving()
    bench.esp.set_parameters([Parameter('unplugged', value=True)])
    assert bench.run(1, bench.power_off) < .5
    bench.esp.set_parameters([Parameter('unplugged', value=False)])
    bench.stays_off()


def test_blocked_wheel_and_phone(bench):
    bench.driving()
    bench.esp.drive.stop('Left wheel not turning' if bench.esp.has_speed else '')      # or STOP on the phone
    bench.run(.5)
    bench.stays_off()
