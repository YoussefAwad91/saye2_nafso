import cv2
import numpy as np

from perception.lane_detector_node import _estimate_lane, _estimate_lanes
from perception.obstacle_detector_node import _interpret_range


def _image_with_lane(left_top, left_bottom, right_top, right_bottom):
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    cv2.line(image, left_top, left_bottom, (0, 0, 0), 3)
    cv2.line(image, right_top, right_bottom, (0, 0, 0), 3)
    return image


def test_lane_offset_is_positive_when_lane_is_left():
    image = _image_with_lane((40, 25), (40, 119), (240, 25), (240, 119))

    detected, offset, heading, confidence = _estimate_lane(
        image, 0.4, 0.2, 70, 2, 0.8, 8)

    assert detected
    assert offset > 0.0
    assert abs(heading) < 0.01
    assert 0.0 < confidence <= 1.0


def test_lane_heading_is_positive_when_lane_points_left():
    image = _image_with_lane((40, 25), (70, 119), (240, 25), (270, 119))

    detected, _, heading, _ = _estimate_lane(
        image, 0.4, 0.2, 70, 2, 0.8, 8)

    assert detected
    assert heading > 0.0


def test_lane_detector_returns_not_detected_without_dark_boundaries():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)

    detected, offset, heading, confidence = _estimate_lane(
        image, 0.4, 0.2, 70, 2, 0.8, 8)

    assert not detected
    assert (offset, heading, confidence) == (0.0, 0.0, 0.0)


def test_lane_detector_selects_centered_pair_from_three_markings():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    for x in (10, 110, 210):
        cv2.line(image, (x, 25), (x, 119), (0, 0, 0), 3)

    detected, offset, _, _ = _estimate_lane(
        image, 0.4, 0.2, 70, 2, 0.8, 8)

    assert detected
    assert abs(offset) < 0.01


def test_lane_detector_reports_available_adjacent_lanes():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    for x in (10, 110, 210, 310):
        cv2.line(image, (x, 25), (x, 119), (0, 0, 0), 3)

    current, left, right = _estimate_lanes(
        image, 0.4, 0.2, 70, 2, 0.8, 8)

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
        image, 0.4, 0.2, 70, 2, 0.8, 8)

    assert current[0]
    assert not left[0]
    assert not right[0]


def test_lane_detector_finds_neighbor_visible_only_in_upper_image():
    image = np.full((120, 320, 3), 220, dtype=np.uint8)
    cv2.line(image, (10, 5), (10, 40), (0, 0, 0), 3)
    for x in (110, 210):
        cv2.line(image, (x, 5), (x, 119), (0, 0, 0), 3)

    current, left, right = _estimate_lanes(
        image, 0.4, 0.15, 70, 2, 0.8, 8)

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
        image, 0.4, 0.35, 70, 2, 0.8, 8)

    assert detected


def test_range_is_detected_only_within_valid_detection_range():
    assert _interpret_range(0.4, 0.02, 4.0, 0.5) == (True, 0.4)
    assert _interpret_range(0.8, 0.02, 4.0, 0.5) == (False, 0.8)
    assert _interpret_range(float('inf'), 0.02, 4.0, 0.5) == (False, float('inf'))
    assert _interpret_range(0.01, 0.02, 4.0, 0.5) == (False, float('inf'))
