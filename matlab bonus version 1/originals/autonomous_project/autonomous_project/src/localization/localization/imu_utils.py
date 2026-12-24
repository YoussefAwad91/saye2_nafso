"""Helpers for interpreting ROS IMU fields."""


def orientation_covariance_unavailable(covariance):
    """Return whether the IMU marks its orientation estimate unavailable."""
    return len(covariance) > 0 and covariance[0] == -1.0
