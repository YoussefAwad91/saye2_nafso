import math
from types import SimpleNamespace

import pytest

from control.mission_logic import (
    alternate_lane,
    nearest_lane_estimate,
    obstacle_rearm_ready,
)
from control.trajectory import (
    lane_change_settled,
    lane_change_heading_gain,
    lane_centering_error,
    lane_change_reference,
    lane_follow_angular_speed,
    lane_follow_speed,
    obstacle_avoidance_reference,
    quintic_blend_derivative,
    rate_limited_angular_speed,
)


def test_lane_change_starts_and_finishes_with_zero_lateral_velocity():
    assert lane_change_reference(0.0, 0.4, 1.0) == (0.0, 0.0)
    end_position, end_heading = lane_change_reference(1.0, 0.4, 1.0)
    assert end_position == pytest.approx(0.4)
    assert end_heading == 0.0
    assert quintic_blend_derivative(0.0) == 0.0
    assert quintic_blend_derivative(1.0) == 0.0


def test_lane_change_reference_has_s_curve_shape():
    first_half, first_heading = lane_change_reference(0.25, 0.4, 1.0)
    midpoint, peak_heading = lane_change_reference(0.5, 0.4, 1.0)
    second_half, second_heading = lane_change_reference(0.75, 0.4, 1.0)

    assert first_half < midpoint < second_half
    assert midpoint == pytest.approx(0.2)
    assert 0.0 < first_heading < peak_heading
    assert 0.0 < second_heading < peak_heading
    assert first_heading == pytest.approx(second_heading)

    for step in range(101):
        lateral, heading = lane_change_reference(step / 100, 0.4, 2.0)
        assert 0.0 <= lateral <= 0.4
        assert abs(heading) <= math.atan(0.4 * 1.875 / 2.0)


def test_lane_change_reference_rejects_nonpositive_length():
    with pytest.raises(ValueError, match='length_m'):
        lane_change_reference(0.5, 0.4, 0.0)

    with pytest.raises(ValueError, match='progress'):
        lane_change_reference(float('nan'), 0.4, 1.0)


def test_obstacle_avoidance_holds_clearance_then_settles_into_lane():
    assert obstacle_avoidance_reference(
        0.0, 0.4, 0.30, 1.3, 2.0, 2.8) == (0.0, 0.0)
    at_clearance = obstacle_avoidance_reference(
        1.3, 0.4, 0.30, 1.3, 2.0, 2.8)
    beside_obstacle = obstacle_avoidance_reference(
        1.6, 0.4, 0.30, 1.3, 2.0, 2.8)
    halfway_settled = obstacle_avoidance_reference(
        2.4, 0.4, 0.30, 1.3, 2.0, 2.8)
    settled = obstacle_avoidance_reference(
        2.8, 0.4, 0.30, 1.3, 2.0, 2.8)

    assert at_clearance == pytest.approx((0.30, 0.0))
    assert beside_obstacle == pytest.approx((0.30, 0.0))
    assert obstacle_avoidance_reference(
        1.6, -0.4, 0.30, 1.3, 2.0, 2.8) == pytest.approx((-0.30, 0.0))
    assert halfway_settled[0] == pytest.approx(0.35)
    assert halfway_settled[1] > 0.0
    assert settled == pytest.approx((0.4, 0.0))

    for step in range(281):
        lateral, _ = obstacle_avoidance_reference(
            step / 100, 0.4, 0.30, 1.3, 2.0, 2.8)
        assert 0.0 <= lateral <= 0.4


def test_post_change_lane_following_uses_closest_lane_estimate():
    message = SimpleNamespace(
        lane_detected=True,
        lateral_offset=0.4,
        heading_error=0.1,
        confidence=0.9,
        left_adjacent_lane_detected=False,
        left_adjacent_lateral_offset=0.0,
        left_adjacent_heading_error=0.0,
        left_adjacent_confidence=0.0,
        right_adjacent_lane_detected=True,
        right_adjacent_lateral_offset=-0.02,
        right_adjacent_heading_error=-0.01,
        right_adjacent_confidence=0.9,
    )

    assert nearest_lane_estimate(message, 0.1) == (-0.02, -0.01)


def test_post_change_lane_following_keeps_current_lane_within_hysteresis():
    message = SimpleNamespace(
        lane_detected=True,
        lateral_offset=0.08,
        heading_error=0.02,
        confidence=0.9,
        left_adjacent_lane_detected=False,
        left_adjacent_lateral_offset=0.0,
        left_adjacent_heading_error=0.0,
        left_adjacent_confidence=0.0,
        right_adjacent_lane_detected=True,
        right_adjacent_lateral_offset=-0.12,
        right_adjacent_heading_error=0.01,
        right_adjacent_confidence=0.9,
    )

    assert nearest_lane_estimate(message, 0.1) == (0.08, 0.02)


def test_lane_change_finishes_at_quintic_path_length():
    assert not lane_change_settled(2.7, 2.8)
    assert lane_change_settled(2.8, 2.8)
    assert lane_change_settled(2.9, 2.8)


def test_lane_change_completion_rejects_invalid_progress_or_length():
    with pytest.raises(ValueError, match='finite'):
        lane_change_settled(float('nan'), 2.8)
    with pytest.raises(ValueError, match='positive'):
        lane_change_settled(2.8, 0.0)


def test_lane_center_offset_factor_sets_signed_offset_from_lane_center():
    assert lane_centering_error(0.0, 0.4, 0.1) == pytest.approx(0.04)
    assert lane_centering_error(0.0, 0.4, -0.1) == pytest.approx(-0.04)


def test_heading_gain_fades_smoothly_at_end_of_lane_change():
    assert lane_change_heading_gain(2.48, 2.0, 2.8, 8.0, 2.5) == 8.0
    assert lane_change_heading_gain(2.64, 2.0, 2.8, 8.0, 2.5) == pytest.approx(5.25)
    assert lane_change_heading_gain(2.8, 2.0, 2.8, 8.0, 2.5) == pytest.approx(2.5)


def test_mission_switches_only_to_a_detected_confident_adjacent_lane():
    assert alternate_lane(0, True, True, 0.8, False, 0.0, 0.1) == 1
    assert alternate_lane(1, True, False, 0.0, True, 0.8, 0.1) == 0
    assert alternate_lane(0, True, False, 0.0, True, 0.8, 0.1) is None
    assert alternate_lane(0, True, True, 0.05, False, 0.0, 0.1) is None
    assert alternate_lane(0, False, True, 0.8, False, 0.0, 0.1) is None


def test_lane_switch_decision_rejects_unknown_lane():
    with pytest.raises(ValueError, match='current_lane'):
        alternate_lane(2, True, True, 1.0, True, 1.0, 0.1)


def test_obstacle_rearm_waits_for_clear_samples_and_distance():
    assert not obstacle_rearm_ready(2, 3, True, (2.1, 0.0), (0.0, 0.0), 2.2)
    assert not obstacle_rearm_ready(3, 3, True, (2.0, 0.0), (0.0, 0.0), 2.2)
    assert obstacle_rearm_ready(3, 3, True, (2.2, 0.0), (0.0, 0.0), 2.2)


def test_obstacle_rearm_waits_until_lane_change_is_settled():
    assert not obstacle_rearm_ready(
        3, 3, True, (3.0, 0.0), (0.0, 0.0), 2.2,
        lane_change_active=True,
    )
    assert obstacle_rearm_ready(
        3, 3, True, (3.0, 0.0), (0.0, 0.0), 2.2,
        lane_change_active=False,
    )


def test_lane_following_slows_near_lane_boundary():
    center_speed = lane_follow_speed(0.15, 0.0, 0.12)
    edge_speed = lane_follow_speed(0.15, 0.12, 0.12)

    assert center_speed == pytest.approx(0.15)
    assert edge_speed == pytest.approx(0.15 * 0.8)
    assert center_speed > lane_follow_speed(0.15, 0.06, 0.12) > edge_speed


def test_lane_following_prioritizes_centering_over_noisy_heading_at_edge():
    speed = lane_follow_speed(0.25, -0.121, 0.12, 0.8)
    angular_speed = lane_follow_angular_speed(
        speed, -0.121, 0.478, 2.5, 1.5, 0.15)

    assert angular_speed < 0.0
    assert angular_speed == pytest.approx(-0.054, abs=0.003)
    assert lane_follow_angular_speed(
        0.25, 0.0, 2.0, 2.5, 1.5, 0.15) == pytest.approx(0.15)


def test_angular_speed_is_rate_limited_and_bounded():
    speed = rate_limited_angular_speed(1.0, 0.0, 0.3, 0.3, 0.05)

    assert speed == pytest.approx(0.015)
    next_speed = rate_limited_angular_speed(-1.0, speed, 0.3, 0.3, 0.05)
    assert next_speed == pytest.approx(0.0)
