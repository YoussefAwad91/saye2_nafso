"""The real link program against the fake ESP32 over a pseudo-terminal, without Gazebo."""
import os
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

    def __init__(self, port, *extra):
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=int(os.environ.get("ROS_DOMAIN_ID", 95)))
        self.command, self.closing, self.sent_at = None, False, 0.
        rclpy.init(domain_id=int(os.environ.get("ROS_DOMAIN_ID", 95)))        # the two programs use the usual, shared context
        settings = [Parameter('port', value=port), *extra]
        settings += [Parameter('garbled', value=0.)] if not any(p.name == 'garbled' for p in extra) else []
        self.esp = self.build(FakeEsp, settings)
        self.thread = threading.Thread(target=self.spin_esp)
        self.thread.start()
        self.link = self.build(EspLinkNode, settings)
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
        before = self.esp.angles
        self.run(3)
        assert [b - a for a, b in zip(before, self.esp.angles)] == pytest.approx([3 * 5.9, 3 * 5.0], rel=.15)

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


@pytest.fixture
def bench(tmp_path):
    bench = Bench(str(tmp_path / 'esp'))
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


def test_the_esp_stops_by_itself(bench):
    bench.driving()
    bench.esp.drive.stop('')        # the stop on the phone
    bench.run(.5)
    bench.stays_off()


def test_a_damaged_command_does_not_stop_the_wheels(tmp_path):
    bench = Bench(str(tmp_path / 'esp'), Parameter('garbled', value=.2))       # one in five: far worse than the car
    try:
        bench.driving()
        assert bench.esp.damaged > 5 and not bench.link.garbled
    finally:
        bench.close()


def test_the_first_esp_program_still_works(tmp_path):
    """It only takes percent, counts backwards, and stops at a damaged command."""
    bench = Bench(str(tmp_path / 'esp'), Parameter('holds_speed', value=False), Parameter('counts_per_turn', value=-454.))
    try:
        bench.driving()
        bench.esp.drive.stop('Invalid command')
        bench.run(1.5)
        assert bench.esp.drive.owner and not bench.link.stopped
    finally:
        bench.close()


def test_swapped_sides(tmp_path):
    bench = Bench(str(tmp_path / 'esp'), Parameter('swap_sides', value=True))
    try:
        bench.command = [6., 3.]       # left faster: that is the ESP32's right
        bench.run(3)
        assert bench.esp.angles[1] > 1.5 * bench.esp.angles[0] > 0
        assert bench.link.places[0] > 1.5 * bench.link.places[1]
    finally:
        bench.close()


def test_a_button_on_the_page_ends_a_stop(bench):
    bench.driving()
    bench.esp.drive.stop('')
    bench.run(.5)
    assert bench.link.stopped
    bench.link.on_wheels_on(None)
    bench.run(1.5)
    assert bench.esp.drive.owner and not bench.link.stopped


def test_speeds_up_gently_but_slows_down_at_once():
    from hardware.esp_link_node import gently
    assert gently([10., 10.], [0., 0.], .5) == [.5, .5]
    assert gently([2., 3.], [8., 9.], .5) == [2., 3.]
    assert gently([0., 0.], [8., 9.], .5) == [0., 0.]
    assert gently([10., 10.], [0., 0.], 0.) == [10., 10.]


def test_steers_while_it_speeds_up():
    from hardware.esp_link_node import gently
    left, right = gently([8., 12.], [1., 1.], .5)
    assert right == 1.5 and left == 1.


def test_the_whole_car_eases_off_when_one_wheel_is_behind():
    from hardware.esp_link_node import easier
    assert easier(1., (5., 7.), (5., 1.)) == pytest.approx(.92) and easier(.6, (-5., -7.), (-5., 0.)) == .6
    assert easier(.9, (5., 7.), (4.6, 6.5)) == pytest.approx(.93) and easier(1., (0., 0.), (0., 0.)) == 1.


def test_a_damaged_switch_on_line_is_sent_again(tmp_path):
    bench = Bench(str(tmp_path / 'esp'))
    try:
        send, lost = bench.link.rover._send, []

        def cable(kind, *words):
            if kind in ('ARM', 'RESET') and len(lost) < 9:
                lost.append(kind)
            else:
                send(kind, *words)
        bench.link.rover._send, publish, times = cable, bench.link.publish, []
        bench.link.publish = lambda *args: (times.append(time.monotonic()), publish(*args))
        bench.driving()
        assert max(b - a for a, b in zip(times, times[1:])) < .35       # the rest of the car stops after .5 s without readings
        assert len(lost) == 9 and not bench.link.stopped
    finally:
        bench.close()


@pytest.mark.parametrize('fault', ['Link timeout', 'Left wheel not turning'], ids=['heard nothing', 'wheel stuck'])
def test_the_car_goes_on_after_the_esp_stopped(tmp_path, fault):
    bench = Bench(str(tmp_path / 'esp'))
    try:
        bench.driving()
        bench.esp.drive.stop(fault)
        bench.run(1.5)
        assert bench.esp.drive.owner and not bench.link.stopped
        for _ in range(4):                      # again and again: that needs a hand, not a program
            bench.esp.drive.stop(fault)
            bench.run(1.)
        assert bench.link.stopped
    finally:
        bench.close()


def test_a_damaged_number_does_not_make_the_esp_deaf(tmp_path):
    bench = Bench(str(tmp_path / 'esp'))
    try:
        bench.driving()
        bench.esp.drive.seq += 5000
        bench.run(1.5)
        assert bench.esp.drive.owner and not bench.link.cuts and not bench.link.stopped
    finally:
        bench.close()


def test_too_fast_slows_both_wheels_and_does_not_stop():
    from hardware.esp_link_node import within
    assert within([1100., 2200.]) == [1000., 2000.]
    assert within([-500., 900.]) == [-500., 900.]
