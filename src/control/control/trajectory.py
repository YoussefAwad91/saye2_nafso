"""Helpers for smooth lateral lane-change trajectories."""

import math

_HEADING_GAIN_FADE_FRACTION = 0.4


def quintic_blend(progress):
    """Return a zero-slope, zero-acceleration blend for progress in [0, 1]."""
    progress = float(progress)
    if not math.isfinite(progress):
        raise ValueError('progress must be finite')
    progress = min(1.0, max(0.0, progress))
    return 6.0 * progress ** 5 - 15.0 * progress ** 4 + 10.0 * progress ** 3


def quintic_blend_derivative(progress):
    """Return the blend derivative with respect to normalized progress."""
    progress = float(progress)
    if not math.isfinite(progress):
        raise ValueError('progress must be finite')
    if progress <= 0.0 or progress >= 1.0:
        return 0.0
    return 30.0 * progress ** 2 * (1.0 - progress) ** 2


def lane_change_reference(progress, lateral_shift_m, length_m):
    """Return desired lateral position and heading along a quintic S-curve."""
    if not math.isfinite(length_m) or length_m <= 0.0:
        raise ValueError('length_m must be finite and positive')
    if not math.isfinite(lateral_shift_m):
        raise ValueError('lateral_shift_m must be finite')
    blend = quintic_blend(progress)
    slope = (
        lateral_shift_m * quintic_blend_derivative(progress) / length_m
    )
    return lateral_shift_m * blend, math.atan(slope)


def obstacle_avoidance_reference(progress_m, lateral_shift_m,
                                 clearance_shift_m, approach_length_m,
                                 obstacle_pass_distance_m, total_length_m):
    """Pass an obstacle at minimum clearance, then settle into the next lane."""
    values = (
        progress_m,
        lateral_shift_m,
        clearance_shift_m,
        approach_length_m,
        obstacle_pass_distance_m,
        total_length_m,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError('obstacle avoidance inputs must be finite')
    if not 0.0 < clearance_shift_m <= abs(lateral_shift_m):
        raise ValueError('clearance shift must be positive and within lane shift')
    if not 0.0 < approach_length_m < obstacle_pass_distance_m < total_length_m:
        raise ValueError('avoidance distances must be strictly increasing')

    direction = math.copysign(1.0, lateral_shift_m)
    clearance_shift = direction * clearance_shift_m
    settle_length = total_length_m - obstacle_pass_distance_m
    if progress_m <= approach_length_m:
        blend_progress = progress_m / approach_length_m
        blend = quintic_blend(blend_progress)
        slope = (
            clearance_shift * quintic_blend_derivative(blend_progress)
            / approach_length_m
        )
        return clearance_shift * blend, math.atan(slope)

    if progress_m <= obstacle_pass_distance_m:
        return clearance_shift, 0.0

    blend_progress = (progress_m - obstacle_pass_distance_m) / settle_length
    blend = quintic_blend(blend_progress)
    slope = (
        (lateral_shift_m - clearance_shift)
        * quintic_blend_derivative(blend_progress)
        / settle_length
    )
    lateral_position = clearance_shift + (
        lateral_shift_m - clearance_shift
    ) * blend
    return lateral_position, math.atan(slope)


def slow_for_turn(speed_mps, turn_rps, max_turn_rps, min_ratio=0.5):
    """Slow down when a turn is sharper than allowed, so the car keeps to its path.

    Speed and turning shrink together, which leaves the shape of the path unchanged.
    """
    values = (speed_mps, turn_rps, max_turn_rps, min_ratio)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('speed and turning values must be finite')
    if max_turn_rps <= 0.0 or not 0.0 < min_ratio <= 1.0:
        raise ValueError('turning limit and smallest ratio must be positive')
    if abs(turn_rps) <= max_turn_rps:
        return speed_mps, turn_rps
    ratio = max(min_ratio, max_turn_rps / abs(turn_rps))
    return speed_mps * ratio, turn_rps * ratio


def lane_change_heading_gain(progress_m, obstacle_pass_distance_m,
                             total_length_m, lane_change_gain,
                             lane_follow_gain):
    """Fade lane-change heading gain over the final part of the settle path."""
    values = (
        progress_m,
        obstacle_pass_distance_m,
        total_length_m,
        lane_change_gain,
        lane_follow_gain,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError('heading gain inputs must be finite')
    if not 0.0 < obstacle_pass_distance_m < total_length_m:
        raise ValueError('pass distance must be within lane-change length')

    settle_length = total_length_m - obstacle_pass_distance_m
    fade_length = settle_length * _HEADING_GAIN_FADE_FRACTION
    fade_start = total_length_m - fade_length
    fade_progress = (progress_m - fade_start) / fade_length
    return lane_change_gain + (
        lane_follow_gain - lane_change_gain
    ) * quintic_blend(fade_progress)


def lane_change_settled(progress_m, total_length_m):
    """Report when progress reaches the end of the planned quintic path."""
    values = (progress_m, total_length_m)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('lane-change progress and length must be finite')
    if total_length_m <= 0.0:
        raise ValueError('lane-change length must be positive')
    return progress_m >= total_length_m


def lane_centering_error(lane_offset_m, lane_width_m, offset_factor):
    """Return lane-center error adjusted by a signed fraction of lane width."""
    values = (lane_offset_m, lane_width_m, offset_factor)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('lane-centering inputs must be finite')
    if lane_width_m <= 0.0:
        raise ValueError('lane_width_m must be positive')
    return lane_offset_m + lane_width_m * offset_factor


def lane_follow_angular_speed(speed_mps, lane_offset_m, heading_error_rad,
                              lateral_gain, heading_gain, max_angular_speed):
    """Compute and bound lane-following angular speed."""
    values = (
        speed_mps,
        lane_offset_m,
        heading_error_rad,
        lateral_gain,
        heading_gain,
        max_angular_speed,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError('lane-follow angular speed inputs must be finite')
    if (speed_mps <= 0.0 or lateral_gain <= 0.0 or heading_gain <= 0.0
            or max_angular_speed <= 0.0):
        raise ValueError('speed, gains, and angular limit must be positive')

    angular_speed = speed_mps * (
        heading_gain * heading_error_rad
        + math.atan2(lateral_gain * lane_offset_m, speed_mps)
    )
    return max(-max_angular_speed, min(max_angular_speed, angular_speed))


def rate_limited_angular_speed(target, previous, max_speed, max_acceleration, dt):
    """Bound angular speed and acceleration for one control step."""
    values = (target, previous, max_speed, max_acceleration, dt)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('angular speed limits and values must be finite')
    if max_speed <= 0.0 or max_acceleration <= 0.0 or dt <= 0.0:
        raise ValueError('angular speed limits and dt must be positive')

    previous = max(-max_speed, min(max_speed, previous))
    target = max(-max_speed, min(max_speed, target))
    max_delta = max_acceleration * dt
    return previous + max(-max_delta, min(max_delta, target - previous))


def lane_follow_speed(cruise_speed_mps, lane_offset_m, max_center_offset_m,
                      min_speed_ratio=0.8):
    """Slow down smoothly as the robot approaches its lane's safe center limit."""
    values = (cruise_speed_mps, lane_offset_m, max_center_offset_m, min_speed_ratio)
    if not all(math.isfinite(value) for value in values):
        raise ValueError('lane-follow speed inputs must be finite')
    if cruise_speed_mps <= 0.0 or max_center_offset_m <= 0.0:
        raise ValueError('cruise speed and center offset limit must be positive')
    if not 0.0 < min_speed_ratio <= 1.0:
        raise ValueError('min_speed_ratio must be in (0.0, 1.0]')

    error_ratio = min(abs(lane_offset_m) / max_center_offset_m, 1.0)
    speed_ratio = 1.0 - (1.0 - min_speed_ratio) * error_ratio ** 2
    return cruise_speed_mps * speed_ratio
