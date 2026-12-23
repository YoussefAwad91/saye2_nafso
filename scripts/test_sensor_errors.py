"""The 'sensors' noise option: repeatable from the seed, really different between seeds, and Normal left alone."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/gazebo/scripts'))
import sensor_errors as errors


def test_same_seed_gives_the_same_errors_and_another_seed_does_not():
    assert errors.motion_errors(21) == errors.motion_errors(21)
    assert errors.motion_errors(21) != errors.motion_errors(22)
    grey = np.full((480, 640, 3), 128, np.uint8)
    first = errors.PictureErrors(21, 640, 480)(grey, 1.2)
    assert np.array_equal(first, errors.PictureErrors(21, 640, 480)(grey, 1.2))
    assert not np.array_equal(first, errors.PictureErrors(21, 640, 480)(grey, 1.3))
    assert not np.array_equal(first, errors.PictureErrors(22, 640, 480)(grey, 1.2))


def test_the_wheels_have_a_shared_error_and_a_side_that_changes_with_the_seed():
    pairs = np.array([[errors.motion_errors(s)[n] for n in ('left_wheel_joint', 'right_wheel_joint')] for s in range(2000)])
    shared, apart = pairs.mean(axis=1) - 1, (pairs[:, 0] - pairs[:, 1]) / 2
    assert abs(shared.std() / errors.WHEELS_COMMON - 1) < .1
    assert abs(apart.std() / errors.WHEELS_APART - 1) < .1
    assert .4 < np.mean(apart > 0) < .6


def test_pictures_get_the_noise_that_was_written_down():
    grey = np.full((480, 640, 3), 128, np.uint8)
    spoil = errors.PictureErrors(23, 640, 480)
    quiet = errors.GLARE_LASTS_S + 1
    a, b = spoil(grey, quiet).astype(float), spoil(grey, quiet + .033).astype(float)
    assert abs((a - b).std() / np.sqrt(2) / errors.PICTURE_NOISE - 1) < .05
    lamp = spoil(grey, errors.GLARE_LASTS_S / 2).astype(float)
    assert lamp.max() > a.max() + 20
