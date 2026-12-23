"""The replay benchmark: camera signs, and that wheels alone and the gyro alone end where they should."""
import math
from types import SimpleNamespace

import numpy as np

import benchmark_sensors as b


def test_camera_reading_gives_the_axle_position_in_the_nearest_lane():
    # The car is 3 cm left of the right lane's centre and points 0.1 rad to the left.
    seen = b.LOOKAHEAD * math.sin(-.1) - .03
    for near, side in ((-.2, -.17), (.2, .23)):
        heading, found = b.lane_position(SimpleNamespace(task=2), (0., seen, -.1), near)
        assert math.isclose(heading, .1) and math.isclose(found, side, abs_tol=1e-9)


def curved_run(gyro_offset):
    t = np.arange(1, 501) * .02
    imu_t = np.arange(1, 1001) * .01
    step = 2 * math.pi * .0425 / b.CPR
    return SimpleNamespace(start=(0., 0., 0.), t=t, dt=np.full(500, .02), speed=np.full(500, .25), wheel_turn=np.full(500, .1),
                           imu_t=imu_t, imu_dt=np.full(1000, .01), gyro=np.full(1000, .1 + gyro_offset), step_var=step ** 2 / 6,
                           track=.183, level='true', task=1, camera=np.empty((0, 3)))


def test_each_method_follows_the_sensor_it_trusts():
    run = curved_run(.01)
    ends = {name: b.fuse(run, **inputs)[3][-1] for name, inputs in
            dict(wheels=dict(wheel='own'), gyro=dict(gyro='own'), imu_more=dict(wheel='own', gyro='own'),
                 encoder_more=dict(wheel='swapped', gyro='swapped')).items()}
    assert abs(ends['wheels'] - 1.) < .02 and abs(ends['gyro'] - 1.1) < .02
    assert ends['imu_more'] > 1.08 and ends['encoder_more'] < 1.02
