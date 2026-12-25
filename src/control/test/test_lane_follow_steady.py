"""The steering must not swing the car, although the camera and the wheels answer late."""

import math
from pathlib import Path

from control.road_frame import HeadingRate
from control.trajectory import lane_follow_angular_speed
import pytest
import yaml

SRC = Path(__file__).resolve().parents[2]


def settings(name):
    with open(SRC / name, encoding='utf-8') as file:
        return yaml.safe_load(file)['lane_controller_node']['ros__parameters']


def drive(lateral_gain, heading_gain, cfg, late_s=0.4, seconds=16.0):
    """Drive from 5 cm beside the middle. Returns the largest angle in the last 4 s, in degrees."""
    dt, speed = 0.05, cfg['cruise_speed_mps']
    y, yaw, sent, angles, rate = -0.05, 0.0, [0.0] * round(late_s / dt), [], HeadingRate()
    for i in range(round(seconds / dt)):
        offset = -y - cfg['camera_lookahead_m'] * math.sin(yaw)      # what the camera reads
        sent.append(lane_follow_angular_speed(
            speed, offset, -yaw, lateral_gain, heading_gain, cfg['max_lane_follow_angular_speed_rps'])
            + cfg.get('heading_d_gain', 0.0) * rate.update(i * dt, -yaw))
        yaw += sent.pop(0) * dt
        y += speed * math.sin(yaw) * dt
        angles.append(abs(math.degrees(yaw)))
    assert abs(y) < 0.05
    return max(angles[-round(4.0 / dt):])


@pytest.mark.parametrize('name', ['bringup/config/params.yaml', 'gazebo/config/sim_params.yaml'])
def test_the_car_settles_with_late_wheels(name):
    cfg = settings(name)
    assert drive(cfg['lateral_gain'], cfg['heading_gain'], cfg) < 0.5
    assert drive(5.0, 4.0, cfg) > 3.0      # the gains of before 24 Dec 2026 kept swinging


def test_the_real_car_settles_too():
    with open(SRC.parent / 'pi/car.yaml', encoding='utf-8') as file:
        cfg = {**settings('bringup/config/params.yaml'), **yaml.safe_load(file)['lane_controller_node']['ros__parameters']}
    assert drive(cfg['lateral_gain'], cfg['heading_gain'], cfg) < 0.5


def test_the_car_and_the_simulation_steer_the_same():
    car, simulation = settings('bringup/config/params.yaml'), settings('gazebo/config/sim_params.yaml')
    assert car == simulation
