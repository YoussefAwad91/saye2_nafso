"""The error graphs must show errors against the truth, and the Compare page must fit its data."""
import math

import numpy as np

import compare_page
from run_data import RunData, added_up, robot_config
import run_plots as plots


def still(n, **columns):
    """A car standing in the right lane for n readings, 0.1 s apart."""
    tab = dict(time_s=np.arange(n) * .1, true_x_m=np.full(n, 1.), true_y_m=np.full(n, -.2), true_yaw_rad=np.zeros(n), lane_change_active=np.zeros(n))
    return {**tab, **{name: np.full(n, value) for name, value in columns.items()}}


def test_a_constant_gyro_offset_is_taken_off_before_adding_up():
    t = np.arange(150) * .01
    _, turned = added_up([(a, .003 + (1. if i >= 50 else 0.)) for i, a in enumerate(t)])
    assert math.isclose(turned[-1], 1., abs_tol=1e-6)


def test_the_camera_is_judged_against_the_nearest_lane():
    run = RunData(2)
    run.lane = [(.1, True, .03, 0, 1), (.2, True, .03, 0, 1), (.3, False, 9., 0, 0)]
    for side in (-.2, .2):                     # the same reading is as right in either lane
        _, error = plots.camera_errors(run, still(10, true_y_m=side))
        assert np.allclose(error, 3.)


def test_missing_readings_matter_near_a_box_or_when_the_car_pauses():
    run = RunData(2)
    run.range = [(.1, None, 1.2), (.5, math.inf, 1.2), (2.5, None, 1.2)]
    run.stop = [(0., False), (2.6, True)]
    assert plots.missing_readings(run, still(40, true_x_m=1.), robot_config()) == ([2.5], [.1])
    assert plots.missing_readings(run, still(40, true_x_m=3.), robot_config()) == ([.1, 2.5], [])


def test_the_compare_page_draws_every_recorded_number():
    for noise, groups in compare_page.DATA['noise'].items():
        axes = compare_page.figure(noise).axes
        for ax, group in zip(axes, groups):
            assert [bar.get_width() for bar in ax.patches] == [value for _, value, _ in group['rows']]
