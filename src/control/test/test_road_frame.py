"""The road estimate must survive late pictures, wrong pictures and a crooked start."""

import math

from control.road_frame import HeadingRate, RoadFrame, SlipTurn, TurnTrim
from control.trajectory import slow_for_turn
import pytest


def picture(road_y, x, y, yaw, lookahead=0.54):
    """Return what the camera reports for a road along x with its lane centre at road_y."""
    return (road_y - y) - lookahead * math.sin(yaw), -yaw, 0.99


def driven(yaw=0.0, y=0.0):
    road = RoadFrame(0.4, 0.54)
    for i in range(20):
        road.add_pose(i * 0.02, i * 0.005, y, yaw)
        road.add_picture(i * 0.02, *picture(0.0, i * 0.005, y, yaw))
    return road


def test_a_crooked_car_still_knows_where_the_road_runs():
    road = driven(yaw=-0.083, y=0.03)
    error, angle = road.errors(0.1, 0.03, -0.083)
    assert error == pytest.approx(-0.03, abs=1e-6)
    assert angle == pytest.approx(0.083, abs=1e-6)


def test_a_late_picture_is_used_where_it_was_taken():
    road = driven()
    for i in range(20):
        road.add_pose(1.0 + i * 0.01, 0.1, 0.0, 0.0)
    road.add_pose(1.2, 0.15, 0.02, 0.2)      # turned since the picture
    assert road.add_picture(1.0, *picture(0.0, 0.1, 0.0, 0.0))
    error, angle = road.errors(0.15, 0.02, 0.2)
    assert error == pytest.approx(-0.02)
    assert angle == pytest.approx(-0.2)


def test_one_wrong_first_picture_does_not_set_the_road():
    road = RoadFrame(0.4, 0.54)
    for i in range(20):
        road.add_pose(i * 0.03, i * 0.0075, 0.0, 0.0)
        good = picture(0.0, i * 0.0075, 0.0, 0.0)
        road.add_picture(i * 0.03, *((0.1, 0.29, 0.99) if i == 0 else good))
    assert road.errors(0.1425, 0.0, 0.0) == pytest.approx((0.0, 0.0), abs=1e-6)


def test_a_wrong_road_is_replaced_when_the_pictures_agree():
    road = driven()
    road.angle = 0.29
    for i in range(10):
        road.add_pose(1.0 + i * 0.03, 0.2, 0.0, 0.0)
        road.add_picture(1.0 + i * 0.03, *picture(0.0, 0.2, 0.0, 0.0))
    assert road.errors(0.2, 0.0, 0.0) == pytest.approx((0.0, 0.0), abs=1e-6)


def test_the_neighbouring_lane_is_not_mistaken_for_this_one():
    road = driven()
    road.add_pose(1.0, 0.2, 0.0, 0.0)
    assert road.add_picture(1.0, *picture(0.4, 0.2, 0.0, 0.0))
    assert road.errors(0.2, 0.0, 0.0)[0] == pytest.approx(0.0, abs=1e-6)


def test_a_wrong_or_impossible_picture_is_ignored():
    road = driven()
    road.add_pose(1.0, 0.2, 0.0, 0.0)
    assert not road.add_picture(1.0, 0.0, 0.25, 0.99)
    assert not road.add_picture(1.0, 0.15, 0.0, 0.99)
    assert not road.add_picture(1.0, math.nan, 0.0, 0.99)
    assert not road.add_picture(1.0, 0.0, 0.0, 0.1)
    assert not road.add_picture(5.0, 0.0, 0.0, 0.99)      # no position at that time
    assert road.errors(0.2, 0.0, 0.0) == pytest.approx((0.0, 0.0), abs=1e-6)


def test_changing_lane_moves_the_aim_one_width():
    road = driven()
    road.change_lane(1)
    assert road.errors(0.1, 0.0, 0.0)[0] == pytest.approx(0.4, abs=1e-6)
    road.change_lane(-1)
    assert road.errors(0.1, 0.0, 0.0)[0] == pytest.approx(0.0, abs=1e-6)


def test_the_pull_of_unequal_motors_is_learned_and_cancelled():
    trim = TurnTrim()
    pull, speed, measured = 0.8, 0.25, 0.0
    for _ in range(600):
        sent = trim.correct(0.1, speed)
        measured = sent + pull * speed
        trim.learn(sent, measured, speed, 0.05)
    assert measured == pytest.approx(0.1, abs=0.005)
    learned = trim.per_metre
    trim.learn(0.1, 0.0, 0.0, 0.05)      # standing still teaches nothing
    assert trim.per_metre == learned == pytest.approx(pull, abs=0.02)


def test_a_late_answer_to_a_quick_turn_is_not_taken_for_a_pull():
    trim = TurnTrim()
    sent = [0.0] * 20 + [-0.6] * 15 + [0.5] * 15 + [0.0] * 20
    for i, command in enumerate(sent):
        trim.learn(command, sent[max(0, i - 4)], 0.25, 0.05)     # wheels 0.2 s late
    assert trim.per_metre == pytest.approx(0.0, abs=1e-9)


def test_commands_from_before_a_stop_are_not_used():
    trim = TurnTrim()
    for _ in range(20):
        trim.learn(0.6, 0.6, 0.25, 0.05)
    trim.restart()
    trim.learn(0.0, 0.0, 0.25, 0.05)
    assert trim.per_metre == pytest.approx(0.0, abs=1e-9)


def test_a_sharp_turn_slows_the_car_and_keeps_the_path():
    assert slow_for_turn(0.25, 0.5, 0.6) == (0.25, 0.5)
    speed, turn = slow_for_turn(0.25, -0.8, 0.6)
    assert turn == pytest.approx(-0.6)
    assert turn / speed == pytest.approx(-0.8 / 0.25)
    assert slow_for_turn(0.25, 5.0, 0.6)[0] == pytest.approx(0.125)      # never crawls


def test_a_trim_without_limit_never_steers():
    trim = TurnTrim(limit_per_m=0.0)
    for _ in range(200):
        trim.learn(0.0, 0.8, 0.5, 0.05)     # the wheels feel a turn that nobody asked for
    assert trim.correct(0.2, 0.5) == 0.2


def test_slip_is_learned_from_the_camera():
    """The wheels go straight, but the car turns right .4 rad each metre: the road seems to turn left."""
    slip, turned = SlipTurn(0.4), 0.0
    slip.update(turned, 0.0)
    for _ in range(200):
        turned += 0.4 * 0.01
        found = slip.update(turned, 0.01)
    assert abs(found - 0.4) < 0.01


def test_heading_rate_follows_the_camera_and_forgets_after_a_gap():
    rate = HeadingRate()
    for i in range(30):
        found = rate.update(i / 30, 0.5 * i / 30)
    assert abs(found - 0.5) < 0.02
    assert rate.update(2.0, 0.3) == 0.0


def test_the_lane_controller_can_be_loaded():
    """No other test opens this file: a typing mistake in it would only show on the car."""
    pytest.importorskip('rclpy')
    from control.lane_controller_node import LaneControllerNode
    assert LaneControllerNode
