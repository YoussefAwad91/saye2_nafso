import math

import pytest

from kinematics.diff_drive import DifferentialDrive


def test_inverse_kinematics_maps_forward_and_turn_commands():
    drive = DifferentialDrive(wheel_radius=0.035, wheel_base=0.16)

    left, right = drive.inverse_kinematics(0.4, 0.0, 0.2, 0.0)

    assert left == pytest.approx((0.4 - 0.16 * 0.2 / 2.0) / 0.035)
    assert right == pytest.approx((0.4 + 0.16 * 0.2 / 2.0) / 0.035)


def test_forward_kinematics_recovers_global_velocity():
    drive = DifferentialDrive(wheel_radius=0.035, wheel_base=0.16)
    heading = math.pi / 4.0
    vx = 0.3 * math.cos(heading)
    vy = 0.3 * math.sin(heading)
    left, right = drive.inverse_kinematics(vx, vy, 0.0, heading)

    actual_vx, actual_vy, actual_omega = drive.forward_kinematics(
        left, right, heading)

    assert actual_vx == pytest.approx(vx)
    assert actual_vy == pytest.approx(vy)
    assert actual_omega == pytest.approx(0.0)


def test_inverse_kinematics_rejects_lateral_motion():
    drive = DifferentialDrive(wheel_radius=0.035, wheel_base=0.16)

    with pytest.raises(ValueError, match='cannot achieve lateral velocity'):
        drive.inverse_kinematics(0.0, 0.1, 0.0, 0.0)
