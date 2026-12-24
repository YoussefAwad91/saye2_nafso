"""Pure mission decisions shared by the mission manager and its tests."""

import math


def alternate_lane(current_lane, current_lane_detected, left_available,
                   left_confidence, right_available, right_confidence,
                   min_confidence):
    """Return an adjacent target lane, or None when a safe switch is unavailable."""
    if current_lane not in (0, 1):
        raise ValueError('current_lane must be 0 (right) or 1 (left)')
    if not current_lane_detected:
        return None

    if current_lane == 0:
        return (
            1 if left_available and left_confidence >= min_confidence else None
        )
    return (
        0 if right_available and right_confidence >= min_confidence else None
    )


def nearest_lane_estimate(lane_info, min_confidence, hysteresis_m=0.05):
    """Prefer the detected lane centre nearest the robot, with current-lane hysteresis."""
    current = (
        lane_info.lane_detected,
        lane_info.lateral_offset,
        lane_info.heading_error,
        lane_info.confidence,
    )
    adjacent = (
        (
            lane_info.left_adjacent_lane_detected,
            lane_info.left_adjacent_lateral_offset,
            lane_info.left_adjacent_heading_error,
            lane_info.left_adjacent_confidence,
        ),
        (
            lane_info.right_adjacent_lane_detected,
            lane_info.right_adjacent_lateral_offset,
            lane_info.right_adjacent_heading_error,
            lane_info.right_adjacent_confidence,
        ),
    )
    available = [
        (float(offset), float(heading))
        for detected, offset, heading, confidence in (current,) + adjacent
        if detected and confidence >= min_confidence
    ]
    if not available:
        return None

    adjacent_available = [
        (float(offset), float(heading))
        for detected, offset, heading, confidence in adjacent
        if detected and confidence >= min_confidence
    ]
    if current[0] and current[3] >= min_confidence and adjacent_available:
        current_estimate = (float(current[1]), float(current[2]))
        closest_adjacent = min(adjacent_available, key=lambda lane: abs(lane[0]))
        if abs(closest_adjacent[0]) + hysteresis_m >= abs(current_estimate[0]):
            return current_estimate
        return closest_adjacent
    return min(available, key=lambda lane: abs(lane[0]))


def obstacle_rearm_ready(clear_samples, required_samples, obstacle_handled,
                         current_position, switch_position, rearm_distance,
                         lane_change_active=False):
    """Check that the obstacle cleared and the robot moved beyond it."""
    if lane_change_active:
        return False
    if clear_samples < required_samples:
        return False
    if obstacle_handled and current_position is not None and switch_position is not None:
        distance = math.hypot(
            current_position[0] - switch_position[0],
            current_position[1] - switch_position[1],
        )
        return distance >= rearm_distance
    return True
