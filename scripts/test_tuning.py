"""Checks of the harsh model, the scoring rules, the trial bookkeeping and the later stop."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace as S
from collections import deque

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/gazebo/scripts'))
from harsh_model import scenario, traction, delay
from tuning_noise import HarshTransport
from sensor_msgs.msg import JointState
from score_tuning import geometry


def test_seeded_ranges_and_streams():
    for seed in [21, 22, 23]:
        a = scenario(seed)
        assert a == scenario(seed)
        assert 0.7 <= a['tof_cap_m'] <= 0.8 and 10 <= a['camera_fps'] <= 15
        assert all((0.1 <= delay(seed, i) <= 0.3 for i in range(100)))
        assert [traction(seed, t, 0) for t in range(40)] == [traction(seed, t, 0) for t in range(40)]


def test_stop_discards_motion_until_fresh_resume():
    published = []
    fake = S(queue=deque([(1.0, None, 0.0)]), stopped=False, resume_after=0.0,
             get_clock=lambda: S(now=lambda: S(nanoseconds=1000000000)),
             command_pub=S(publish=published.append))
    HarshTransport.stop(fake, S(data=True))
    assert not fake.queue and fake.stopped
    assert list(published[-1].velocity) == [0.0, 0.0]
    motion = JointState()
    motion.velocity = [1.0, 1.0]
    HarshTransport.command(fake, motion)
    assert not fake.queue
    HarshTransport.stop(fake, S(data=False))
    assert not fake.queue
    motion.header.stamp.sec = 0
    HarshTransport.command(fake, motion)
    assert not fake.queue
    fake.get_clock = lambda: S(now=lambda: S(nanoseconds=1100000000))
    motion.header.stamp.sec = 1
    motion.header.stamp.nanosec = 100000000
    fake.seed = 21
    fake.index = 0
    HarshTransport.command(fake, motion)
    assert len(fake.queue) == 1


def test_whole_envelope_not_axle_finish_and_collision():
    assert geometry((0, 10.02, -0.2, 0))[2] < 10
    assert geometry((0, 10.05, -0.2, 0))[2] > 10
    assert geometry((0, 4.0, -0.2, 0))[1] < 0
    assert geometry((0, 4.0, 0.2, 0))[1] > 0


def test_optional_params_last_and_noise_routing(tmp_path):
    import importlib.util
    from unittest.mock import patch
    from launch import LaunchContext
    spec = importlib.util.spec_from_file_location('sim_launch',
                                                  ROOT / 'src/gazebo/launch/sim.launch.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    extra = tmp_path / 'extra.yaml'
    extra.write_text('/**:\n  ros__parameters: {}\n')
    for noise in ['false', 'true', 'harsh']:
        for override in ['', str(extra)]:
            c = LaunchContext()
            c.launch_configurations.update(task='2', headless='true', camera='true', rviz='true',
                                           noisy=noise, seed='21', extra_params=override,
                                           floor='plain', paused='false')
            with patch.object(m, 'Node', side_effect=lambda **kw: kw):
                actions = m.launch_setup(c)
            nodes = [a for a in actions if isinstance(a, dict)]
            assert all((n['parameters'][-1] == override for n in nodes if override
                        and 'parameters' in n))
            bridge = next((n for n in nodes if n['package'] == 'ros_gz_bridge'))
            assert bool(bridge['remappings']) == (noise == 'harsh')


def test_only_the_corridor_changes_the_tape_limit():
    from evaluate_simulation import expected_settings

    def limits(floor):
        settings = expected_settings(2, 'true', 21, floor=floor)
        return settings
    plain, corridor = limits('plain'), limits('corridor')
    changed = {(node, name) for node in plain for name in plain[node] if plain[node][name] != corridor[node][name]}
    assert changed == {('/lane_detector_node', 'black_threshold'), ('/lane_detector_node', 'max_relative_brightness')} and plain.keys() == corridor.keys()


def test_harsh_wheel_errors_reach_the_wheels():
    import importlib.util
    import rclpy
    from launch import LaunchContext
    from launch.actions import ExecuteProcess
    from launch.utilities import perform_substitutions
    spec = importlib.util.spec_from_file_location('sim_launch',
                                                  ROOT / 'src/gazebo/launch/sim.launch.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    for noise, topic in [('true', 'wheel_commands'), ('harsh', 'simulation/delayed_wheel_commands')]:
        c = LaunchContext()
        c.launch_configurations.update(task='2', headless='true', camera='true', rviz='true',
                                       noisy=noise, seed='21', extra_params='', floor='plain', paused='false')
        commands = [[perform_substitutions(c, word) for word in a.cmd]
                    for a in m.launch_setup(c) if type(a) is ExecuteProcess]
        command = next(w for w in commands if w[1].endswith('wheel_command_bridge.py'))
        ros = rclpy.context.Context()
        rclpy.init(args=command[2:], context=ros)
        node = rclpy.create_node('wheel_command_bridge_node', context=ros,
                                 automatically_declare_parameters_from_overrides=True)
        assert node.get_parameter('wheel_command_topic').value == topic
        node.destroy_node()
        rclpy.shutdown(context=ros)


def test_corridor_only_swaps_the_floor_and_the_light():
    import importlib.util
    import xml.etree.ElementTree as ET
    spec = importlib.util.spec_from_file_location('sim_launch',
                                                  ROOT / 'src/gazebo/launch/sim.launch.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    plain = ROOT / 'src/gazebo/worlds/task2_two_lane.sdf'
    copy = Path(m.corridor_world(str(plain)))
    before, after = (ET.parse(f).getroot().find('world') for f in (plain, copy))
    copy.unlink()

    def sizes(world):
        return {e.get('name'): [(g.findtext('pose'), g.findtext('.//size')) for g in e.iter('visual')]
                + [e.findtext('pose')] for e in world.findall('model') if e.get('name') != 'floor'}
    assert sizes(before) == sizes(after) and len(sizes(after)) == 3
    assert [e.get('name') for e in after.findall('model')].count('floor') == 1
    assert len(after.findall('scene')) == 1
    assert {e.get('type') for e in after.findall('light')} == {'point'}


def test_short_adjacent_request_starts_without_waiting_for_more_drift():
    from control.lane_controller_node import LaneControllerNode
    from control.road_frame import RoadFrame
    from control.trajectory import obstacle_avoidance_reference
    from geometry_msgs.msg import Pose
    from unittest.mock import Mock
    pose = Pose()
    pose.orientation.w = 1.0
    road = RoadFrame(0.4, 0.54)
    road.angle, road.centre, road.seen = 0.0, 0.125, 10.0     # 12.5 cm right of its lane
    fake = S(road=road, _pose=lambda: (0.0, 0.0, 0.0), requested_lane=0, applied_lane=1, lane_change=None,
             lane_info=S(lane_detected=True, right_adjacent_lane_detected=True,
                         right_adjacent_lateral_offset=-0.275, right_adjacent_confidence=0.8),
             odometry=S(header=S(stamp=S(sec=10, nanosec=0)), pose=S(pose=pose)),
             lane_stamp=10.0, min_adjacent_confidence=0.1, obstacle_clearance_shift=0.32,
             lane_width=0.4, max_center_offset=0.08, lane_center_offset=0.0,
             get_clock=lambda: S(now=lambda: S(nanoseconds=10000000000)),
             _yaw_from_quaternion=LaneControllerNode._yaw_from_quaternion,
             _publish_lane_change_active=Mock(), get_logger=lambda: Mock())
    LaneControllerNode._try_start_lane_change(fake)
    assert fake.applied_lane == 0 and fake.lane_change['clearance_shift'] == pytest.approx(0.275)
    road.centre = 0.125
    fake._publish_lane_change_active.assert_called_once_with(True)
    for progress in [0.0, 0.4, 0.75, 1.5, 2.1]:
        assert all(math.isfinite(v) for v in obstacle_avoidance_reference(
            progress, -0.275, 0.275, 0.75, 1.5, 2.1))
    for offset, confidence, stamp in [(float('nan'), 0.8, 10.0), (-0.275, float('inf'), 10.0),
                                      (0.275, 0.8, 10.0), (-0.275, 0.8, 9.0), (-0.275, 0.01, 10.0),
                                      (-float('inf'), 0.8, 10.0)]:
        fake.applied_lane = 1
        fake.lane_change = None
        fake.lane_info.right_adjacent_lateral_offset = offset
        fake.lane_info.right_adjacent_confidence = confidence
        fake.lane_stamp = stamp
        LaneControllerNode._try_start_lane_change(fake)
        assert fake.lane_change is None
    fake.lane_stamp = 10.0
    fake.lane_info.right_adjacent_lateral_offset = -0.275
    fake.lane_info.right_adjacent_confidence = 0.8
    for correction in [0.275, 0.3]:
        fake.lane_center_offset = correction
        LaneControllerNode._try_start_lane_change(fake)
        assert fake.lane_change is None
    fake.lane_center_offset = 0.0
    road.centre = -0.125
    fake.requested_lane = 1
    fake.applied_lane = 0
    fake.lane_info.left_adjacent_lane_detected = True
    fake.lane_info.left_adjacent_lateral_offset = 0.275
    fake.lane_info.left_adjacent_confidence = 0.8
    LaneControllerNode._try_start_lane_change(fake)
    assert fake.lane_change['clearance_shift'] == 0.275 and fake.applied_lane == 1
    fake.lane_change_approach_length = 0.75
    fake.obstacle_pass_distance = 1.5
    fake.lane_change_length = 2.1
    for progress in [0.1, 0.4, 0.75, 1.6, 2.1]:
        actual = LaneControllerNode._reference_curvature(fake, progress, 0.275, 0.275)
        ahead, behind = (obstacle_avoidance_reference(p, 0.275, 0.275, 0.75, 1.5, 2.1)[1]
                         for p in (progress + 0.01, progress - 0.01))
        expected = (ahead - behind) / 0.02
        assert abs(actual - expected) < 1e-12
    fake.applied_lane = 0
    fake.lane_change = None
    fake.odometry.header.stamp.sec = 9
    LaneControllerNode._try_start_lane_change(fake)
    assert fake.lane_change is None


def test_historical_finish_crossing_cannot_pass_after_rollback(tmp_path):
    import json
    from score_tuning import score
    samples = tmp_path / 'task2-true-21-samples.jsonl'
    samples.with_name('task2-true-21-launch.log').write_text('')

    def run(final_x):
        rows = []
        for i in range(11):
            stamp = {'sec': i // 10, 'nanosec': i % 10 * 100000000}
            rows.append({'topic': 'evaluation/ground_truth',
                         'message': {'header': {'stamp': stamp},
                                     'pose': {'pose': {'position': {'x': 10.1 if i < 5 else final_x,
                                         'y': -0.2}, 'orientation': {'w': 1.0, 'x': 0.0, 'y': 0.0,
                                             'z': 0.0}}}, 'twist': {'twist': {'linear': {'x': 0.0,
                                                 'y': 0.0}, 'angular': {'z': 0.0}}}}})
        samples.write_text(''.join((json.dumps(r) + '\n' for r in rows)))
        return score(samples, {'reason': 'mission_finish', 'launch_exit': 0, 'wall_s': 1.0})['failure']
    assert 'rear_not_finished' not in run(10.1)
    assert 'rear_not_finished' in run(10.02)
    assert 'finish_not_sustained' in run(10.02)
    log = samples.with_name('task2-true-21-launch.log')
    stop = '[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n'
    placed = '[INFO] [create-4]: process has finished cleanly [pid 9]\n'
    ended = '[INFO] [lane_controller_node-10]: process has finished cleanly [pid 9]\n'
    log.write_text(placed + stop + ended)
    assert 'program_ended_early' not in run(10.1)
    for text in (ended, ended.replace('finished cleanly', 'died')):
        log.write_text(placed + text + stop)
        assert 'program_ended_early' in run(10.1)


def test_a_batch_never_reports_an_old_run_for_new_settings(tmp_path):
    import json
    import run_many
    old, new = tmp_path / 'old.yaml', tmp_path / 'new.yaml'
    old.write_text('a: 1')
    new.write_text('a: 2')
    folder = tmp_path / 'task1_true_21'
    folder.mkdir()
    saved = dict(reason='mission_finish', extra_params_contents='a: 1', source_hashes=run_many.source_hashes())
    summary = folder / 'task1-true-21-summary.json'
    summary.write_text(json.dumps(saved))
    run_many.run_one(folder, 1, 'true', 21, old)      # same settings and code: kept
    for extra in (new, None):
        with pytest.raises(SystemExit):
            run_many.run_one(folder, 1, 'true', 21, extra)
    summary.write_text(json.dumps(dict(saved, source_hashes={})))
    with pytest.raises(SystemExit):
        run_many.run_one(folder, 1, 'true', 21, old)


def _recording(tmp_path, poses, log=''):
    """Task 1 recording from (time, x, y, speed) rows."""
    import json
    samples = tmp_path / 'task1-true-21-samples.jsonl'
    samples.with_name('task1-true-21-launch.log').write_text(log)
    samples.write_text(''.join(json.dumps(
        {'topic': 'evaluation/ground_truth',
         'message': {'header': {'stamp': {'sec': int(t), 'nanosec': round(t % 1 * 1e9)}},
                     'pose': {'pose': {'position': {'x': x, 'y': y}, 'orientation': {'w': 1., 'x': 0., 'y': 0., 'z': 0.}}},
                     'twist': {'twist': {'linear': {'x': v, 'y': 0.}, 'angular': {'z': 0.}}}}}) + '\n' for t, x, y, v in poses))
    from score_tuning import score
    return score(samples, {'reason': 'mission_finish', 'launch_exit': 0, 'wall_s': 1.}, 1)['failure'].split(';')


def test_a_crossing_between_two_recorded_poses_cannot_pass(tmp_path):
    edge = .2 - .01 - .1066   # the car's side is on the tape here
    close = [(0., .15, 0., 0.), (.1, .16, edge - .002, .25), (.2, .185, edge - .002, .25)]
    assert 'outer_tape_too_close_to_tell' in _recording(tmp_path, close)
    assert 'outer_tape_overlap' not in _recording(tmp_path, close)
    roomy = [(t, x, 0., v) for t, x, _, v in close]
    assert not any('tape' in r for r in _recording(tmp_path, roomy))


def test_recording_must_begin_before_the_car_moves(tmp_path):
    assert 'start_not_recorded' in _recording(tmp_path, [(0., .4, 0., .25), (.1, .42, 0., .25)])
    assert 'start_not_recorded' not in _recording(tmp_path, [(0., .15, 0., 0.), (.1, .15, 0., 0.)])


def test_a_crash_while_closing_cannot_pass(tmp_path):
    poses = [(0., .15, 0., 0.), (.1, .15, 0., 0.)]
    began = '[INFO] [localization_node-14]: process started with pid [9]\n'
    stop = '[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n'
    fine = '[INFO] [localization_node-14]: process has finished cleanly [pid 9]\n'
    crash = "[ERROR] [localization_node-14]: process has died [pid 9, exit code -11, cmd 'x'].\n"
    assert 'program_closed_badly' not in _recording(tmp_path, poses, began + stop + fine)
    for end in ('', crash):
        assert 'program_closed_badly' in _recording(tmp_path, poses, began + stop + end)


@pytest.mark.parametrize('name', ['gazebo-1', 'parameter_bridge-5'])
def test_gazebo_crashing_after_the_drive_does_not_fail_it(tmp_path, name):
    poses = [(0., .15, 0., 0.), (.1, .15, 0., 0.)]
    began = f'[INFO] [{name}]: process started with pid [9]\n'
    stop = '[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n'
    crash = f"[ERROR] [{name}]: process has died [pid 9, exit code -11, cmd 'x'].\n"
    stuck = f"[ERROR] [{name}]: process[{name}] failed to terminate '5' seconds after receiving 'SIGINT'\n"
    after = _recording(tmp_path, poses, began + stop + stuck + crash)
    assert not {'program_closed_badly', 'runtime_or_control_failure'} & set(after)
    assert 'program_ended_early' in _recording(tmp_path, poses, began + crash + stop)     # during the drive it still counts


def test_slip_proxy_uses_joint_names_not_message_order():
    from sensor_noise_adapter import SensorNoiseAdapter
    seed = next((s for s in range(100) if traction(s, 4.0, 0) != traction(s, 4.0, 1)))
    published = []
    fake = S(previous=None, slip_previous=None, slip_angles=None, seed=seed, noisy=False,
             get_parameter=lambda name: S(value=True), stamp=SensorNoiseAdapter.stamp,
             joint_pub=S(publish=published.append))
    msg = JointState()
    msg.name = ['right_wheel_joint', 'left_wheel_joint', 'caster_joint']
    msg.header.stamp.sec = 3
    msg.header.stamp.nanosec = 970000000
    msg.position = [0.0, 0.0, 0.0]
    SensorNoiseAdapter.wheels(fake, msg)
    msg.header.stamp.sec = 4
    msg.header.stamp.nanosec = 0
    msg.position = [0.1, 0.2, 0.3]
    SensorNoiseAdapter.wheels(fake, msg)
    assert abs(published[-1].position[0] - 0.1 / traction(seed, 4.0, 1)) < 1e-12
    assert abs(published[-1].position[1] - 0.2 / traction(seed, 4.0, 0)) < 1e-12
    assert published[-1].position[2] == 0.3


def test_resume_rejects_changed_parameters_and_foreign_rows(tmp_path):
    import pytest, json
    from tune_simulation import eligible, campaign_plan, settings, trial
    setting = settings()[0]
    identity = {'a': 'hash'}
    row = dict(campaign='test', source_identity=identity, setting=setting['id'], stage=setting['stage'],
               noise='harsh', seed=21, **setting['params'])
    assert eligible(row, 'test', identity, setting)
    assert not eligible(row, 'foreign', identity, setting)
    assert not eligible(row, 'test', {'a': 'other'}, setting)
    changed = dict(setting, params=dict(setting['params'], cruise_speed_mps=0.3))
    assert not eligible(row, 'test', identity, changed)
    path, pin = campaign_plan(tmp_path, 'test', identity, [setting])
    pin['refine'] = [changed]
    path.write_text(json.dumps(pin))
    assert campaign_plan(tmp_path, 'test', identity, [setting])[1]['refine'] == [changed]
    with pytest.raises(RuntimeError):
        campaign_plan(tmp_path, 'test', identity, [changed])
    run = tmp_path / 'runs' / 'test-coarse-00-harsh-21'
    run.mkdir(parents=True)
    (run / 'score.json').write_text(json.dumps(row))
    from unittest.mock import patch
    with patch('tune_simulation.source_identity', return_value=identity):
        with pytest.raises(RuntimeError, match='identity/parameters mismatch'):
            trial(changed, 'harsh', 21, S(output=tmp_path, campaign='test'))


def test_fixed_later_finish_keeps_switch_and_lane_guards():
    from control.mission_manager_node import MissionManagerNode
    from nav_msgs.msg import Odometry
    from unittest.mock import Mock
    node = S(finished=False, completed_switches=2, required_switches=2, lane_change_active=False,
             target_lane=0, finish_x=10.55, finish_by_distance=False, travelled=None, latest_position=None, road_yaw=0.,
             _stamp=MissionManagerNode._stamp, _maybe_rearm=Mock(),
             get_logger=lambda: Mock())
    msg = Odometry()
    for x in [10.0435, 10.5, 10.549]:
        msg.pose.pose.position.x = x
        MissionManagerNode._on_odometry(node, msg)
        assert not node.finished
    msg.pose.pose.position.x = 10.55
    node.lane_change_active = True
    MissionManagerNode._on_odometry(node, msg)
    assert not node.finished
    node.lane_change_active = False
    node.completed_switches = 1
    MissionManagerNode._on_odometry(node, msg)
    assert not node.finished
    node.completed_switches = 2
    node.target_lane = 1
    MissionManagerNode._on_odometry(node, msg)
    assert not node.finished
    node.target_lane = 0
    MissionManagerNode._on_odometry(node, msg)
    assert node.finished


def test_without_a_gyro_the_finish_is_the_distance_along_the_road():
    from control.mission_manager_node import MissionManagerNode
    from nav_msgs.msg import Odometry
    from unittest.mock import Mock
    node = S(finished=False, completed_switches=0, required_switches=0, lane_change_active=False,
             target_lane=0, finish_x=10.55, finish_by_distance=True, travelled=None, latest_position=None,
             road_yaw=0., _stamp=MissionManagerNode._stamp, _maybe_rearm=Mock(), get_logger=lambda: Mock())
    drift = math.atan2(.6, .8)       # the estimate thinks the road points this way

    def move(along, across=0., yaw=0.):
        msg = Odometry()
        msg.pose.pose.position.x, msg.pose.pose.position.y = .15 + .8 * along - .6 * across, .6 * along + .8 * across
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin((drift + yaw) / 2), math.cos((drift + yaw) / 2)
        MissionManagerNode._on_odometry(node, msg)
        return round(node.travelled - .15, 6)

    assert move(0.) == 0. and move(5.) == 5.
    assert move(4.9) == 4.9 and move(5.) == 5.        # a small step back is not road driven
    node.lane_change_active = True
    assert move(6., .4, .5) == 6.                     # going sideways is not road driven either
    node.lane_change_active = False
    assert move(10.3, .4) == 10.3 and not node.finished
    move(10.45, .4)
    assert node.finished
