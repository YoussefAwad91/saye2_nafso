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
