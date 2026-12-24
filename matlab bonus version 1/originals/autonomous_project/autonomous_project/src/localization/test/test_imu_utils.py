import numpy as np

from localization.imu_utils import orientation_covariance_unavailable


def test_orientation_covariance_unavailable_accepts_numpy_array():
    covariance = np.zeros(9)
    covariance[0] = -1.0

    assert orientation_covariance_unavailable(covariance)


def test_orientation_covariance_available_for_zero_covariance():
    assert not orientation_covariance_unavailable(np.zeros(9))
