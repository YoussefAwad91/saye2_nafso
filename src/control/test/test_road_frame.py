"""The road estimate must survive late pictures, wrong pictures and a crooked start."""

import math

from control.road_frame import RoadFrame, TurnTrim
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
    road = RoadFrame(0.4, 0.54)
    road.add_pose(1.0, 0.0, 0.0, 0.0)
    road.add_pose(1.2, 0.05, 0.02, 0.2)      # turned since the picture
    assert road.add_picture(1.0, *picture(0.0, 0.0, 0.0, 0.0))
    error, angle = road.errors(0.05, 0.02, 0.2)
    assert error == pytest.approx(-0.02)
    assert angle == pytest.approx(-0.2)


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
    for _ in range(200):
        measured = trim.correct(0.1, speed) + pull * speed
        trim.learn(0.1, measured, speed, 0.05)
    assert measured == pytest.approx(0.1, abs=0.001)
    trim.learn(0.1, 0.0, 0.0, 0.05)      # standing still teaches nothing
    assert trim.per_metre == pytest.approx(pull, abs=0.01)
