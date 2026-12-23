"""Detect the black lane boundaries in the forward camera image."""

import math
import signal

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from cv_bridge import CvBridge, CvBridgeError
from interfaces.msg import LaneInfo
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def _summarize_lane(rows, centers, widths, image_center, lane_width_m,
                    min_valid_rows, image_height):
    """Return detection, offset, heading, and confidence for one lane."""
    if len(rows) < min_valid_rows:
        return False, 0.0, 0.0, 0.0

    rows = np.asarray(rows, dtype=np.float64)
    centers = np.asarray(centers, dtype=np.float64)
    widths = np.asarray(widths, dtype=np.float64)
    order = np.argsort(rows)
    group_size = max(1, len(order) // 3)
    far_indices = order[:group_size]
    near_indices = order[-group_size:]

    if (len(rows) != len(centers) or len(rows) != len(widths)
            or not np.all(np.isfinite(rows)) or not np.all(np.isfinite(centers))
            or not np.all(np.isfinite(widths)) or np.any(widths <= 0.0)):
        return False, 0.0, 0.0, 0.0
    metric_offsets = (image_center - centers) * lane_width_m / widths
    lateral_offset = float(np.median(metric_offsets[near_indices]))
    # Camera calibration: hfov=1.4 rad, downward pitch=.480 rad. Update both if the mount changes.
    focal_px = (2.0 * image_center + 1.0) / (2.0 * math.tan(.7))
    ground_distances = focal_px * lane_width_m / (widths * math.cos(.480))
    separation = (float(np.median(ground_distances[far_indices]))
                  - float(np.median(ground_distances[near_indices])))
    if (separation <= 1e-6
            or np.median(rows[near_indices]) <= np.median(rows[far_indices])):
        return False, 0.0, 0.0, 0.0
    heading_error = math.atan2(
        float(np.median(metric_offsets[far_indices])) - lateral_offset,
        separation)
    confidence = min(1.0, len(rows) / max(min_valid_rows, image_height * 0.2))
    return True, lateral_offset, heading_error, confidence


def _find_tape(grayscale, black_threshold, max_relative_brightness):
    """Mark tape: pixels that are black, or clearly darker than the floor around them.

    A blurred picture turns the thin, far tape grey, so a fixed limit alone loses it.
    """
    black = grayscale <= black_threshold
    if max_relative_brightness <= 0.0:
        return black
    side = 61      # px, several times the width of the nearest tape line
    floor = cv2.blur(cv2.dilate(grayscale, np.ones((1, side), np.uint8)), (side, 1))
    darker = cv2.subtract(floor, grayscale) > 30      # grey levels, above the camera's grain
    return black | (darker & (grayscale < max_relative_brightness * floor.astype(np.float32)))


def _estimate_lanes(image, lane_width_m, roi_top_fraction, black_threshold,
                    min_line_width_px, max_lane_width_fraction, min_valid_rows,
                    max_relative_brightness=0.0):
    """Return estimates for the current, left-adjacent, and right-adjacent lanes."""
    height, width = image.shape[:2]
    if height < 2 or width < 2:
        empty_lane = (False, 0.0, 0.0, 0.0)
        return empty_lane, empty_lane, empty_lane

    roi_top = int(height * roi_top_fraction)
    grayscale = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    dark_pixels = _find_tape(grayscale[roi_top:, :], black_threshold, max_relative_brightness)
    image_center = (width - 1) / 2.0
    min_separation = max(2 * min_line_width_px, int(width * 0.03))
    max_separation = width * max_lane_width_fraction
    max_line_width = max(min_line_width_px, int(width * 0.12))

    lane_rows = {'current': [], 'left': [], 'right': []}
    lane_centers = {'current': [], 'left': [], 'right': []}
    lane_widths = {'current': [], 'left': [], 'right': []}
    for row_index, row in enumerate(dark_pixels):
        pixels = np.flatnonzero(row)
        if pixels.size < 2:
            continue

        breaks = np.flatnonzero(np.diff(pixels) > 1) + 1
        runs = np.split(pixels, breaks)
        line_centers = [
            float(run.mean())
            for run in runs
            if min_line_width_px <= run.size <= max_line_width
        ]
        if len(line_centers) < 2:
            continue

        pairs = []
        for left_x, right_x in zip(line_centers, line_centers[1:]):
            separation = right_x - left_x
            if min_separation <= separation <= max_separation:
                pairs.append(((left_x + right_x) / 2.0, separation))
        if not pairs:
            continue

        pairs.sort(key=lambda pair: pair[0])
        current_index = min(
            range(len(pairs)),
            key=lambda index: abs(pairs[index][0] - image_center),
        )
        selected_pairs = {'current': current_index}
        if current_index > 0:
            selected_pairs['left'] = current_index - 1
        if current_index + 1 < len(pairs):
            selected_pairs['right'] = current_index + 1

        for role, pair_index in selected_pairs.items():
            center_x, separation = pairs[pair_index]
            lane_rows[role].append(roi_top + row_index)
            lane_centers[role].append(center_x)
            lane_widths[role].append(separation)

    estimates = {}
    for role in ('current', 'left', 'right'):
        estimates[role] = _summarize_lane(
            lane_rows[role],
            lane_centers[role],
            lane_widths[role],
            image_center,
            lane_width_m,
            min_valid_rows,
            height,
        )
    if estimates['current'][0]:
        for role in ('left', 'right'):
            if estimates[role][0]:
                estimates[role] = (
                    estimates[role][0],
                    estimates[role][1],
                    estimates['current'][2],
                    estimates[role][3],
                )
    return estimates['current'], estimates['left'], estimates['right']


def _estimate_lane(image, lane_width_m, roi_top_fraction, black_threshold,
                   min_line_width_px, max_lane_width_fraction, min_valid_rows):
    """Return the current-lane estimate for existing callers."""
    return _estimate_lanes(
        image,
        lane_width_m,
        roi_top_fraction,
        black_threshold,
        min_line_width_px,
        max_lane_width_fraction,
        min_valid_rows,
    )[0]


class LaneDetectorNode(Node):
    """Publish lane centre offset and heading from the forward camera."""

    def __init__(self):
        super().__init__('lane_detector_node')
        self.declare_parameter('image_topic')
        self.declare_parameter('lane_info_topic')
        self.declare_parameter('lane_width_m')
        self.declare_parameter('roi_top_fraction')
        self.declare_parameter('black_threshold')
        self.declare_parameter('max_relative_brightness', 0.0)
        self.declare_parameter('min_line_width_px')
        self.declare_parameter('max_lane_width_fraction')
        self.declare_parameter('min_valid_rows')

        self.lane_width_m = self.get_parameter('lane_width_m').value
        self.roi_top_fraction = self.get_parameter('roi_top_fraction').value
        self.black_threshold = self.get_parameter('black_threshold').value
        self.max_relative_brightness = self.get_parameter('max_relative_brightness').value
        self.min_line_width_px = self.get_parameter('min_line_width_px').value
        self.max_lane_width_fraction = self.get_parameter(
            'max_lane_width_fraction').value
        self.min_valid_rows = self.get_parameter('min_valid_rows').value
        self._validate_parameters()

        self.bridge = CvBridge()
        image_topic = self.get_parameter('image_topic').value
        lane_info_topic = self.get_parameter('lane_info_topic').value
        self.publisher = self.create_publisher(LaneInfo, lane_info_topic, 10)
        self.subscription = self.create_subscription(
            Image, image_topic, self._on_image, qos_profile_sensor_data)

    def _validate_parameters(self):
        if self.lane_width_m <= 0.0:
            raise ValueError('lane_width_m must be positive')
        if not 0.0 <= self.roi_top_fraction < 1.0:
            raise ValueError('roi_top_fraction must be in [0.0, 1.0)')
        if not 0 <= self.black_threshold <= 255:
            raise ValueError('black_threshold must be in [0, 255]')
        if not 0.0 <= self.max_relative_brightness < 1.0:
            raise ValueError('max_relative_brightness must be in [0.0, 1.0)')
        if self.min_line_width_px < 1:
            raise ValueError('min_line_width_px must be positive')
        if not 0.0 < self.max_lane_width_fraction <= 1.0:
            raise ValueError('max_lane_width_fraction must be in (0.0, 1.0]')
        if self.min_valid_rows < 1:
            raise ValueError('min_valid_rows must be positive')

    def _on_image(self, image_msg):
        try:
            image = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
        except CvBridgeError as error:
            self.get_logger().warning(f'Unable to convert camera image: {error}')
            return

        current_lane, left_lane, right_lane = _estimate_lanes(
            image,
            self.lane_width_m,
            self.roi_top_fraction,
            self.black_threshold,
            self.min_line_width_px,
            self.max_lane_width_fraction,
            self.min_valid_rows,
            self.max_relative_brightness,
        )
        lane_info = LaneInfo()
        lane_info.header = image_msg.header
        (lane_info.lane_detected, lane_info.lateral_offset,
         lane_info.heading_error, lane_info.confidence) = current_lane
        (lane_info.left_adjacent_lane_detected,
         lane_info.left_adjacent_lateral_offset,
         lane_info.left_adjacent_heading_error,
         lane_info.left_adjacent_confidence) = left_lane
        (lane_info.right_adjacent_lane_detected,
         lane_info.right_adjacent_lateral_offset,
         lane_info.right_adjacent_heading_error,
         lane_info.right_adjacent_confidence) = right_lane
        self.publisher.publish(lane_info)


def main(args=None):
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LaneDetectorNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not closing:
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
