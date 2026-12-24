import math
from pathlib import Path

import cv2
import numpy as np
import pytest

import yaml

from perception.lane_detector_node import (_estimate_lane, _estimate_lanes, _summarize_lane,
                                           camera_mount)
from perception.obstacle_detector_node import _interpret_range

SRC = Path(__file__).resolve().parents[2]
# View across, tilt and height of the camera that the drawn pictures below assume.
CAMERA = (1.4, .480, .0875)


def _perspective(image):
    # Give the old image fixtures a physical near/far width baseline.
    h, w = image.shape[:2]
    cx = (w - 1) / 2
    source = np.float32([[0, 0], [w - 1, 0], [0, h - 1], [w - 1, h - 1]])
    target = np.float32([[cx * .55, 0], [cx * 1.45, 0], [0, h - 1], [w - 1, h - 1]])
    return cv2.warpPerspective(image, cv2.getPerspectiveTransform(source, target), (w, h),
                               borderValue=(220, 220, 220))


def _image_with_lane(left_top, left_bottom, right_top, right_bottom):
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    cv2.line(image, left_top, left_bottom, (0, 0, 0), 3)
    cv2.line(image, right_top, right_bottom, (0, 0, 0), 3)
    return image


def test_lane_offset_is_positive_when_lane_is_left():
    image = _image_with_lane((40, 25), (40, 119), (240, 25), (240, 119))

    detected, offset, heading, confidence = _estimate_lane(
        _perspective(image), 0.4, 0.2, 70, 2, 0.8, 8, CAMERA)

    assert detected
    assert offset > 0.0
    assert abs(heading) < 0.01
    assert 0.0 < confidence <= 1.0


def test_lane_heading_is_positive_when_lane_points_left():
    image = _image_with_lane((100, 25), (70, 119), (220, 25), (310, 119))

    detected, _, heading, _ = _estimate_lane(
        _perspective(image), 0.4, 0.2, 70, 2, 0.8, 8, CAMERA)

    assert detected
    assert heading > 0.0


def test_lane_detector_returns_not_detected_without_dark_boundaries():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)

    detected, offset, heading, confidence = _estimate_lane(
        _perspective(image), 0.4, 0.2, 70, 2, 0.8, 8, CAMERA)

    assert not detected
    assert (offset, heading, confidence) == (0.0, 0.0, 0.0)


def test_lane_detector_selects_centered_pair_from_three_markings():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    for x in (10, 110, 210):
        cv2.line(image, (x, 25), (x, 119), (0, 0, 0), 3)

    detected, offset, _, _ = _estimate_lane(
        _perspective(image), 0.4, 0.2, 70, 2, 0.8, 8, CAMERA)

    assert detected
    assert abs(offset) < 0.01


def test_lane_detector_reports_available_adjacent_lanes():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    for x in (10, 110, 210, 310):
        cv2.line(image, (x, 25), (x, 119), (0, 0, 0), 3)

    current, left, right = _estimate_lanes(
        _perspective(image), 0.4, 0.2, 70, 2, 0.8, 8, CAMERA)

    assert current[0]
    assert abs(current[1]) < 0.01
    assert left[0]
    assert left[1] > 0.0
    assert right[0]
    assert right[1] < 0.0


def test_lane_detector_marks_adjacent_lane_unavailable_without_boundaries():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    for x in (110, 210):
        cv2.line(image, (x, 25), (x, 119), (0, 0, 0), 3)

    current, left, right = _estimate_lanes(
        _perspective(image), 0.4, 0.2, 70, 2, 0.8, 8, CAMERA)

    assert current[0]
    assert not left[0]
    assert not right[0]


def test_lane_detector_finds_neighbor_visible_only_in_upper_image():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    cv2.line(image, (10, 5), (10, 60), (0, 0, 0), 3)
    for x in (110, 210):
        cv2.line(image, (x, 5), (x, 119), (0, 0, 0), 3)

    current, left, right = _estimate_lanes(
        _perspective(image), 0.4, 0.15, 70, 2, 0.8, 8, CAMERA)

    assert current[0]
    assert left[0]
    assert left[1] > 0.0
    assert abs(left[2] - current[2]) < 0.01
    assert not right[0]


def test_lane_detector_detects_perspective_boundaries_in_upper_roi():
    image = np.full((240, 320, 3), 220, dtype=np.uint8)
    cv2.line(image, (140, 35), (0, 150), (0, 0, 0), 4)
    cv2.line(image, (180, 35), (319, 150), (0, 0, 0), 4)

    detected, _, _, _ = _estimate_lane(
        _perspective(image), 0.4, 0.35, 70, 2, 0.8, 8, CAMERA)

    assert detected


def test_range_is_detected_only_within_valid_detection_range():
    assert _interpret_range(0.4, 0.02, 4.0, 0.5) == (True, 0.4)
    assert _interpret_range(0.8, 0.02, 4.0, 0.5) == (False, 0.8)
    assert _interpret_range(float('inf'), 0.02, 4.0, 0.5) == (False, float('inf'))
    assert _interpret_range(0.01, 0.02, 4.0, 0.5) == (False, float('inf'))


def test_metric_heading_separates_perspective_offset_from_yaw():
    # Project two parallel physical ground lines through an independent pinhole.
    focal, height, pitch = 640 / (2 * math.tan(1.4 / 2)), .0899, .480
    for offset in [-.10, 0., .10]:
        for heading in [-.2, 0., .2]:
            rows, centers, widths = [], [], []
            for x in np.linspace(.10, .65, 60):
                depth = x * math.cos(pitch) + height * math.sin(pitch)
                left = offset + x * math.tan(heading) + .2 / math.cos(heading)
                right = offset + x * math.tan(heading) - .2 / math.cos(heading)
                u_left = 319.5 - focal * left / depth
                u_right = 319.5 - focal * right / depth
                rows.append(
                    239.5 + focal * (height * math.cos(pitch) - x * math.sin(pitch)) / depth)
                centers.append((u_left + u_right) / 2)
                widths.append(u_right - u_left)
            detected, _, actual, _ = _summarize_lane(
                rows, centers, widths, 319.5, .4, 8, 480, CAMERA)
            assert detected and actual == pytest.approx(heading, abs=1e-12)


def test_lane_summary_rejects_impossible_rows_and_widths():
    good_rows, good_centers = list(range(8)), [100.] * 8
    for rows, centers, widths in [
            (good_rows, good_centers, [0.] * 8),
            (good_rows, good_centers, [float('nan')] * 8),
            (good_rows, good_centers, [float('inf')] * 8),
            (good_rows, good_centers, [100.] * 8),
            ([1.] * 8, good_centers, list(range(100, 108))),
            (good_rows, good_centers, list(range(108, 100, -1))),
            (good_rows, [100.] * 7, [100.] * 8)]:
        assert not _summarize_lane(rows, centers, widths, 319.5, .4, 8, 480, CAMERA)[0]


def _road_with_a_pale_far_tape():
    """Light floor, two black tapes and a third, thin and blurred to grey."""
    image = np.full((120, 200, 3), 200, dtype=np.uint8)
    for row in range(20, 120):
        half = 20 + row // 3
        image[row, 100 - half:104 - half] = 0
        image[row, 100 + half:104 + half] = 0
        if row < 70:
            image[row, 100 - 3 * half + 20:103 - 3 * half + 20] = 110
    return image


def test_a_pale_far_tape_is_found_by_comparing_it_with_the_floor():
    arguments = (_road_with_a_pale_far_tape(), 0.4, 0.15, 70, 2, 0.8, 8, CAMERA)
    assert not _estimate_lanes(*arguments)[1][0]
    current, left, _ = _estimate_lanes(*arguments, max_relative_brightness=0.7)
    assert current[0] and left[0]


def test_uneven_light_alone_is_not_taken_for_tape():
    image = np.repeat(np.linspace(90, 230, 200).astype(np.uint8)[None, :], 120, axis=0)
    image = np.repeat(image[:, :, None], 3, axis=2)
    lanes = _estimate_lanes(
        image, 0.4, 0.15, 70, 2, 0.8, 8, CAMERA, max_relative_brightness=0.7)
    assert not any(lane[0] for lane in lanes)


def _road(third_tape, floor=70, tape=25):
    """Three tapes seen from the car. The third one is thin and hardly darker than the floor."""
    rng = np.random.default_rng(1)
    image = np.full((480, 640), float(floor))
    rows = np.arange(480)
    for place, shade in ((-0.5, tape), (0.5, tape)) + (((-1.5, third_tape),) if third_tape else ()):
        lane = 4.1 * (rows - 28)
        for row in rows[45:]:
            centre, half = 320 + place * lane[row], max(1.0, 0.025 * lane[row])
            image[row, max(0, int(centre - half)):max(0, int(centre + half) + 1)] = shade
    image += rng.normal(0, 5, image.shape)
    return np.repeat(np.clip(image, 0, 255).astype(np.uint8)[:, :, None], 3, axis=2)


def test_a_tape_the_rows_miss_is_found_one_lane_width_away():
    plain = (0.4, 0.15, 35, 2, 0.8, 8, CAMERA)
    assert not _estimate_lanes(_road(52), *plain)[1][0]
    current, left, right = _estimate_lanes(_road(52), *plain, min_neighbour_contrast=0.13)
    assert current[0] and left[0] and not right[0]
    assert left[1] == pytest.approx(current[1] + 0.4)
    assert not _estimate_lanes(_road(None), *plain, min_neighbour_contrast=0.13)[1][0]


def _settings(path):
    return yaml.safe_load((SRC / path).read_text())


def _road_picture(camera, offset, heading, tapes):
    """Draw the taped floor as this camera sees it. offset: car left of its lane centre."""
    hfov, pitch, height = camera
    focal = 320 / math.tan(hfov / 2)
    right, down = np.meshgrid((np.arange(640) - 319.5) / focal, (np.arange(480) - 239.5) / focal)
    fall = math.sin(pitch) + down * math.cos(pitch)
    away = height / np.maximum(fall, 1e-3)
    ahead = away * (math.cos(pitch) - down * math.sin(pitch))
    across = offset + ahead * math.sin(heading) - away * right * math.cos(heading)
    image = np.full((480, 640), 150, np.uint8)
    for tape in tapes:
        image[(fall > 1e-3) & (np.abs(across - tape) < .01)] = 25
    return np.repeat(image[:, :, None], 3, axis=2)


def test_the_cars_own_camera_sees_the_lane_beside_it():
    camera = camera_mount(_settings('description/config/robot_params.yaml'))
    settings = _settings('gazebo/config/sim_params.yaml')
    use = settings['lane_detector_node']['ros__parameters']
    arguments = (use['lane_width_m'], use['roi_top_fraction'], use['black_threshold'],
                 use['min_line_width_px'], use['max_lane_width_fraction'], use['min_valid_rows'],
                 camera, use['max_relative_brightness'], use['min_neighbour_contrast'])
    looks_ahead = settings['lane_controller_node']['ros__parameters']['camera_lookahead_m']
    for offset in (-.05, 0., .05):
        for heading in (-.04, 0., .04):
            both = _road_picture(camera, offset, heading, (-.2, .2, .6))
            current, left, right = _estimate_lanes(both, *arguments)
            assert current[0] and left[0] and not right[0]
            assert current[2] == pytest.approx(-heading, abs=.01)
            assert left[1] - current[1] == pytest.approx(.4, abs=.05)      # read further ahead
            # The controller must be told where along the road this offset was read.
            camera_x = .179
            expected = -offset - (looks_ahead - camera_x) * math.sin(heading)
            assert current[1] == pytest.approx(expected, abs=.005)
            alone = _road_picture(camera, offset, heading, (-.2, .2))
            assert not _estimate_lanes(alone, *arguments)[1][0]
