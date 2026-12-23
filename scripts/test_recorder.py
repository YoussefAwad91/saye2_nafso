"""The settings recorder must survive lost and late replies, and never invent an answer."""
from types import SimpleNamespace

import evaluate_simulation as recorder
import pytest
import rclpy
from rcl_interfaces.msg import ParameterType, ParameterValue

NAME = '/lane_controller_node'


class Client:
    """Stands in for one program: keeps each request so the test decides when it is answered."""

    def __init__(self):
        self.ready = True
        self.lists, self.gets = [], []

    def services_are_ready(self):
        return self.ready

    def list_parameters(self, callback):
        self.lists.append(callback)

    def get_parameters(self, names, callback):
        self.gets.append(callback)


def reply(value):
    return SimpleNamespace(exception=lambda: None, result=lambda: value)


NAMES = reply(SimpleNamespace(result=SimpleNamespace(names=['speed'])))


def values(speed):
    return reply(SimpleNamespace(
        values=[ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=speed)]))


@pytest.fixture
def run(tmp_path, monkeypatch):
    clock = [100.]
    monkeypatch.setattr(recorder.time, 'monotonic', lambda: clock[0])
    rclpy.init()
    node = recorder.Capture(None, tmp_path)
    client = Client()
    node.param_clients = {NAME: client}

    def ask(after=0.):
        clock[0] += after
        node.capture_parameters()
    yield node, client, ask
    node.destroy_node()
    rclpy.shutdown()


def test_every_program_must_confirm_every_setting(tmp_path):
    extra = tmp_path / 'extra.yaml'
    extra.write_text('lane_controller_node:\n  ros__parameters:\n    cruise_speed_mps: 0.3\n')
    asked = recorder.expected_settings(2, 'harsh', 22, extra)
    assert asked['/lane_controller_node']['cruise_speed_mps'] == .3
    assert asked['/wheel_command_bridge_node']['wheel_command_topic'] == 'simulation/delayed_wheel_commands'
    assert recorder.settings_problems(asked, asked) == []
    for name in asked:
        assert recorder.settings_problems(asked, {n: v for n, v in asked.items() if n != name})
    slow = {**asked, '/lane_controller_node': {**asked['/lane_controller_node'], 'cruise_speed_mps': .25}}
    assert recorder.settings_problems(asked, slow) == [
        '/lane_controller_node cruise_speed_mps: expected 0.3, reported 0.25']


class Time:
    """Stands in for Gazebo's clock service."""

    def __init__(self):
        self.asked, self.failed = [], False

    def ask(self, request):
        self.asked.append(request)

    def busy(self):
        return False


def opened(hold):
    node = SimpleNamespace(truth=[], resolved={}, param_clients={NAME: None}, stream=SimpleNamespace(write=lambda _: None, flush=lambda: None))
    run = recorder.Run(node, Time(), hold, 0.)
    assert run.step(1.) is None and run.clock.asked == []      # a program has not answered yet
    node.resolved[NAME] = {}
    run.step(2.)
    assert run.clock.asked == ['multi_step: 200, pause: true'] and run.state == 'opening'
    node.truth.append(0)
    run.step(3.)
    assert run.state == 'opening'      # Gazebo may still be showing the short look, and it pauses when that ends
    run.step(3.6)
    return node, run


def test_the_car_stands_still_until_start_and_can_stop_and_continue():
    node, run = opened(hold=True)
    for t in (4., 50., 5000.):       # waiting is never a timeout
        assert run.step(t) is None and run.state == 'ready'
    run.step(5001., ['start'])
    assert run.state == 'driving' and run.clock.asked[-1] == 'pause: false' and run.stops == 0
    run.step(5002., ['stop'])
    assert run.state == 'stopped' and run.clock.asked[-1] == 'pause: true' and run.stops == 1
    assert run.step(9000.) is None
    run.step(9001., ['start'])
    assert run.state == 'driving' and run.driven < 5
    assert run.step(9002., ['end']) == 'interrupted'


def test_a_batch_run_starts_by_itself():
    assert opened(hold=False)[1].state == 'driving'


def test_a_start_that_moves_nothing_is_asked_again():
    node, run = opened(hold=False)
    assert run.clock.asked.count('pause: false') == 1
    run.step(5.)
    assert run.clock.asked.count('pause: false') == 1
    run.step(7.)
    assert run.clock.asked.count('pause: false') == 2
    node.truth.append(0)
    run.step(8.)
    run.step(20.)                    # paused in Gazebo later on: that is left alone
    assert run.clock.asked.count('pause: false') == 2


def test_play_and_pause_pressed_in_gazebo_are_noticed():
    node, run = opened(hold=True)
    node.truth.append(0)
    run.step(4.)                     # a late pose from before the start
    assert run.state == 'ready'
    node.truth.append(0)
    run.step(10.)
    assert run.state == 'driving' and run.stops == 0
    run.step(15.)
    node.truth.append(0)
    run.step(16.)
    assert run.stops == 1


def test_a_silent_program_ends_the_opening():
    node = SimpleNamespace(truth=[], resolved={}, param_clients={NAME: None}, stream=SimpleNamespace(write=lambda _: None, flush=lambda: None))
    assert recorder.Run(node, Time(), True, 0.).step(91.) == 'programs_not_ready'


def states(node):
    return [state for _, state in node.param_log[NAME]]


def test_a_lost_first_reply_is_asked_again(run):
    node, client, ask = run
    ask()
    ask(1.)
    assert len(client.lists) == 1  # still inside the time limit
    ask(recorder.REPLY_LIMIT_S)
    client.lists[1](NAMES)
    client.gets[0](values(.25))
    assert node.resolved == {NAME: {'speed': .25}}
    assert states(node) == ['asked', 'asked again (2)', 'answered']


def test_a_lost_second_reply_is_asked_again(run):
    node, client, ask = run
    ask()
    client.lists[0](NAMES)
    ask(recorder.REPLY_LIMIT_S)
    client.lists[1](NAMES)
    client.gets[1](values(.25))
    assert node.resolved == {NAME: {'speed': .25}}


def test_a_late_reply_cannot_replace_a_newer_one(run):
    node, client, ask = run
    ask()
    client.lists[0](NAMES)
    ask(recorder.REPLY_LIMIT_S)
    client.gets[0](values(9.))
    assert node.resolved == {}
    client.lists[1](NAMES)
    client.gets[1](values(.25))
    client.gets[0](values(9.))
    assert node.resolved == {NAME: {'speed': .25}}


def test_no_answer_stays_missing(run):
    node, client, ask = run
    client.ready = False
    ask()
    client.ready = True
    for _ in range(5):
        ask(recorder.REPLY_LIMIT_S)
    assert node.resolved == {}
    assert states(node)[:3] == ['service not ready', 'asked', 'asked again (2)']


def test_a_real_program_is_read(tmp_path):
    rclpy.init()
    program = rclpy.create_node(NAME[1:])
    program.declare_parameter('speed', .25)
    node = recorder.Capture(None, tmp_path)
    try:
        end = recorder.time.monotonic() + 8
        while NAME not in node.resolved and recorder.time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            rclpy.spin_once(program, timeout_sec=.05)
        assert node.resolved[NAME]['speed'] == .25
    finally:
        node.destroy_node()
        program.destroy_node()
        rclpy.shutdown()
