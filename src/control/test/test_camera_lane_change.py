"""Task 2: the lane change steers on the camera, so wheels that count wrong cannot turn it crooked."""

import math

from control.lane_controller_node import LaneControllerNode
from control.mission_manager_node import MissionManagerNode
from control.road_frame import Ahead
from interfaces.msg import LaneInfo
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Int8

LOOK, WIDTH, SPEED, DT = 0.55, 0.40, 0.25, 0.025


@pytest.fixture
def make():
    """A node with the settings of the car, a clock set by hand, and a list of what it sends."""
    made = []

    def node(kind, **extra):
        from pathlib import Path
        src = Path(__file__).resolve().parents[2]
        files = [src / 'bringup/config/params.yaml', src / 'bringup/config/wheels_only.yaml',
                 src.parent / 'pi/car.yaml', src.parent / 'pi/task2.yaml']
        rclpy.init(args=['--ros-args', *(a for f in files for a in ('--params-file', str(f))),
                         *(a for k, v in extra.items() for a in ('-p', f'{k}:={v}'))])
        it = kind()
        it.t = 100.0
        it.get_clock = lambda: type('C', (), {'now': lambda _: type('T', (), {'nanoseconds': int(it.t * 1e9)})()})()
        made.append(it)
        return it
    yield node
    for it in made:
        it.destroy_node()
    rclpy.try_shutdown()


def stamped(message, t):
    message.header.stamp.sec, message.header.stamp.nanosec = int(t), int((t - int(t)) * 1e9)
    return message


def drive(node, wheel_turn_error, metres, reading_in_new_lane=False, width=WIDTH):
    """Drive a perfect car from the right lane. The wheels report wheel_turn_error rad/s that never happens."""
    sent = []
    node.publisher.publish = sent.append
    y = yaw = lie = x = 0.0
    node._on_target_lane(Int8(data=0))
    for i in range(round(metres / SPEED / DT)):
        node.t += DT
        node._on_stop(Bool(data=False))
        lie += wheel_turn_error * DT
        odometry = stamped(Odometry(), node.t)
        odometry.pose.pose.position.x = x
        odometry.pose.pose.orientation.z, odometry.pose.pose.orientation.w = math.sin((yaw + lie) / 2), math.cos((yaw + lie) / 2)
        odometry.twist.twist.linear.x = SPEED
        node._on_odometry(odometry)
        offset = -y / math.cos(yaw) - LOOK * math.tan(yaw)
        if reading_in_new_lane and y > 0.6 * width:      # the detector found the lane again and names the one it is in now
            offset += width
        node._on_lane_info(stamped(LaneInfo(lane_detected=True, lateral_offset=offset, heading_error=-yaw, confidence=0.9), node.t))
        if i == 20:
            node._on_target_lane(Int8(data=1))
        node._control_step()
        yaw += sent[-1].angular.z * DT
        x, y = x + SPEED * DT * math.cos(yaw), y + SPEED * DT * math.sin(yaw)
    return y, yaw


@pytest.mark.parametrize('wheel_turn_error', [0.0, 0.4, -0.4])
def test_the_lane_change_ends_in_the_next_lane_whatever_the_wheels_say(make, wheel_turn_error):
    node = make(LaneControllerNode, wheels_late_s=0.0, camera_lookahead_m=LOOK)
    y, yaw = drive(node, wheel_turn_error, 4.0)
    assert y == pytest.approx(WIDTH, abs=0.02) and abs(yaw) < 0.05
    assert node.lane_change is None and not node.failed


def test_it_goes_on_when_the_detector_starts_to_name_the_new_lane(make):
    node = make(LaneControllerNode, wheels_late_s=0.0, camera_lookahead_m=LOOK)
    assert drive(node, 0.0, 4.0, reading_in_new_lane=True)[0] == pytest.approx(WIDTH, abs=0.02)


def test_a_new_drive_forgets_a_lane_change_that_was_not_finished(make):
    node = make(LaneControllerNode, wheels_late_s=0.0, camera_lookahead_m=LOOK)
    drive(node, 0.0, 1.0)
    assert node.lane_change
    node._on_stop(Bool(data=True))
    node._on_target_lane(Int8(data=0))
    node.t += 1.5
    node._on_stop(Bool(data=False))
    assert node.lane_change is None and node.applied_lane == 0 and not node.lane_changed


def test_a_late_picture_is_carried_forward_by_what_was_ordered_since():
    ahead = Ahead(0.2)
    for i in range(20):
        ahead.order(i * 0.05, 0.4, 0.5, 0.05)
    driven, beside, heading = ahead.predict(0.975, 0.0, 0.0)      # taken after the last order: only .2 s of them still to come
    assert driven == pytest.approx(0.08) and heading == pytest.approx(-0.1)
    assert beside < 0.0      # turning left, so the lane moves to the right


def test_without_the_distance_sensor_it_changes_lane_by_distance(make):
    node = make(MissionManagerNode, change_lane_by_distance=True, change_lane_at_m='[1.0, 4.6]')
    lanes = []
    for cm in range(15, 700, 5):
        odometry = stamped(Odometry(), node.t)
        odometry.pose.pose.position.x, odometry.pose.pose.orientation.w = cm / 100, 1.0
        node._on_odometry(odometry)
        if not lanes or lanes[-1][1] != node.target_lane:
            lanes.append((cm, node.target_lane))
    first, second = Parameter('x', value=[1.0, 4.6]).value
    assert lanes == [(15, 0), (round(100 * first), 1), (round(100 * second), 0)]


def test_it_never_goes_right_into_the_wall(make):
    """The second lane is on the left. Beside the right lane there is a wall."""
    node = make(LaneControllerNode, camera_lookahead_m=LOOK)
    node._on_target_lane(Int8(data=1))      # a drive that wrongly thinks it starts in the left lane
    node._on_stop(Bool(data=False))
    node._on_lane_info(stamped(LaneInfo(lane_detected=True, confidence=0.9), node.t))
    node._on_target_lane(Int8(data=0))
    assert node.lane_change is None and node.applied_lane == 1


@pytest.mark.parametrize('seed', range(6))
def test_the_real_cars_delay_and_slipping_tyre(make, seed):
    """Pictures .15 s old, wheels .2 s late, and kicks from the right tyre as measured on 24 Dec."""
    import random
    node, r = make(LaneControllerNode, camera_lookahead_m=LOOK), random.Random(seed)
    sent, seen, orders, track = [], [], [0.0] * 8, []
    node.publisher.publish = sent.append
    y = yaw = x = kick = 0.0
    node._on_target_lane(Int8(data=0))
    for i in range(round(2.4 / SPEED / DT)):
        node.t += DT
        node._on_stop(Bool(data=False))
        odometry = stamped(Odometry(), node.t)
        odometry.pose.pose.position.x, odometry.pose.pose.orientation.w = x, 1.0
        odometry.twist.twist.linear.x = SPEED
        node._on_odometry(odometry)
        seen.append((node.t, -y / math.cos(yaw) - LOOK * math.tan(yaw) + r.gauss(0, 0.005), -yaw + r.gauss(0, 0.016)))
        if i % 3 == 0 and i >= 6:
            t, offset, heading = seen[-7]
            node._on_lane_info(stamped(LaneInfo(lane_detected=True, lateral_offset=offset, heading_error=heading, confidence=0.9), t))
        if x >= 0.2 and node.requested_lane == 0:
            node._on_target_lane(Int8(data=1))
        node._control_step()
        orders.append(sent[-1].angular.z)
        kick = r.gauss(0, 0.55) if i % 40 == 0 else kick
        yaw += (orders[-9] + kick * SPEED) * DT
        x, y = x + SPEED * DT * math.cos(yaw), y + SPEED * DT * math.sin(yaw)
        track.append(y)
    print(f'ends {100 * y:.1f} cm, {math.degrees(yaw):.0f} deg; most right {100 * min(track):.1f}, most left {100 * max(track):.1f}')
    assert not node.failed and min(track) > -0.09 and max(track) < WIDTH + 0.09
    assert y == pytest.approx(WIDTH, abs=0.07)


@pytest.mark.parametrize('known, lane', [(True, 1), (False, 0)])
def test_at_a_box_it_takes_the_free_lane_even_when_that_is_not_in_the_picture(make, known, lane):
    """The camera looks down, so at a box the next lane is often not found yet. The course has two."""
    from interfaces.msg import ObstacleInfo
    node = make(MissionManagerNode, other_lane_known=known)
    node._on_lane_info(LaneInfo(lane_detected=True, confidence=0.9))
    node._on_obstacle_info(ObstacleInfo(detected=True, distance=1.1))
    assert node.target_lane == lane


@pytest.mark.parametrize('distances, wanted', [
    ([math.nan], None),                                         # a silent sensor: do not start
    ([2.0, 1.6, math.inf, 1.6, math.nan, 1.5, 1.6], []),        # nothing nearer than 1.2 m
    ([math.inf, 1.5, math.inf, 1.18, math.inf], [1]),      # far away it misses every other time
    ([2.0, 1.5, 1.3, 1.18, 1.1, 1.0, 0.9, 0.8, 0.7], [1])])     # changes at 1.2 m, once
def test_the_box_starts_the_change(distances, wanted):
    from types import SimpleNamespace as Some
    from control.car_tests_node import CarTests as Tests
    sent, clock = [], [0.0]
    car = Some(change_at=[0.35], box_at=1.2, boxes_near=0, two_lanes=True, use={}, pose=(0.0, 0.0, 0.0), lookahead=LOOK, ahead=2.0,
               lane=LaneInfo(lane_detected=True), follow_command=(0.0, 0.0), now=lambda: clock[0], fresh=lambda *_: True, say=print,
               seen={}, lane_wanted=Some(publish=lambda m: sent.append(m.data)), power=['', ''], told=0.0)
    readings = iter(distances)
    see = lambda: Tests.on_range(car, Some(range=next(readings), header=Some(stamp=Some(sec=0, nanosec=0))))
    see()
    test = Tests.follow(car, 300, before=(0.0, 0.0), changes=car.change_at)
    try:
        next(test)
    except StopIteration as end:
        assert wanted is None and 'NOT STARTED' in end.value[0]
        return
    for _ in distances[1:]:
        clock[0] += 0.1
        see()
        next(test)
    assert sent == [0] + wanted


@pytest.mark.parametrize('offset, pause, stops', [(0.01, 0.5, False), (0.24, 0.1, True)])
def test_a_hiccup_does_not_stop_it_but_leaving_the_lane_does(offset, pause, stops):
    from types import SimpleNamespace as Some
    from control.car_tests_node import CarTests as Tests
    clock, seen = [0.0], [0.0]
    car = Some(box_at=1.2, boxes_near=0, two_lanes=True, use={}, pose=(0.0, 0.0, 0.0), lookahead=LOOK, ahead=2.0, say=print,
               lane=LaneInfo(lane_detected=True, lateral_offset=offset), follow_command=(0.0, 0.0), now=lambda: clock[0],
               fresh=lambda kind, s=.5: kind != 'lane' or clock[0] - seen[0] < s, lane_wanted=Some(publish=lambda m: None))
    test, end = Tests.follow(car, 300, before=(0.0, 0.0), changes=[0.35]), None
    try:
        for i in range(20):
            next(test)
            car.lane.lateral_offset = min(offset, .03 * i)      # it slides out, it does not jump
            clock[0] += pause
            seen[0] = clock[0] if i % 2 else seen[0]
    except StopIteration as stop:
        end = stop.value[0]
    assert ('left the lane' in (end or '')) == stops


def test_the_second_box_counts_as_soon_as_the_car_is_settled_in_the_new_lane():
    """Once it saw box 2 at 1.32 m, waited for a counted distance, and hit it."""
    from types import SimpleNamespace as Some
    from control.car_tests_node import CarTests as Tests
    sent, clock = [], [0.0]
    car = Some(box_at=1.5, boxes_near=0, two_lanes=True, use={}, pose=(0.0, 0.0, 0.0), lookahead=LOOK, ahead=2.0, say=print, seen={},
               lane=LaneInfo(lane_detected=True), follow_command=(0.0, 0.0), now=lambda: clock[0], fresh=lambda *_: True,
               lane_wanted=Some(publish=lambda m: sent.append(m.data)))
    test = Tests.follow(car, 400, before=(0.0, 0.0), changes=[0.35, 4.6])
    y = 0.0
    for i in range(80):             # box 1 at 1.5 m, across in 3 s, box 2 1.4 m ahead of the settled car
        clock[0] += 0.05
        car.pose = (car.pose[0] + 0.0125, 0.0, 0.0)
        y = min(0.4, y + 0.01) if len(sent) > 1 else y
        car.lane.lateral_offset = -y
        next(test)
        Tests.on_range(car, Some(range=1.4 if y == 0.0 or y > 0.35 else 0.6))
        if len(sent) == 3:
            break
        assert y > 0.29 or len(sent) < 3
    assert sent == [0, 1, 0] and y > 0.29


def test_a_missed_picture_in_a_turn_does_not_change_the_lane_count(make):
    """The car turns 26 degrees left between two pictures. Its own place stays, the one 59 cm ahead moves 25 cm."""
    node = make(LaneControllerNode, camera_lookahead_m=0.589)
    node.lane_changed, node.camera_lane = True, (node.t, 0.2, 0.0)
    ahead = 0.2 + 0.589 * math.sin(-0.45)
    node.t += 0.15
    node._on_lane_info(stamped(LaneInfo(lane_detected=True, lateral_offset=ahead, heading_error=-0.45, confidence=0.9), node.t))
    assert ahead - 0.01 < node.camera_lane[1] < 0.2
