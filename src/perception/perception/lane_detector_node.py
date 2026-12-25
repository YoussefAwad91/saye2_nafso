"""Detect the black lane boundaries in the forward camera image."""

import math
import os
import signal

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from cv_bridge import CvBridge, CvBridgeError
from interfaces.msg import LaneInfo
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
import yaml


def camera_mount(robot):
    """Return the camera's view across (rad), downward tilt (rad) and height (m)."""
    camera = robot['sensors']['camera']
    return camera['hfov'], camera['pitch'], camera['z'] + robot['wheels']['radius']


def _summarize_lane(rows, centers, widths, image_center, lane_width_m,
                    min_valid_rows, image_height, camera):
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
    hfov, pitch, _ = camera
    focal_px = (2.0 * image_center + 1.0) / (2.0 * math.tan(hfov / 2.0))
    ground_distances = focal_px * lane_width_m / (widths * math.cos(pitch))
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


def _runs(dark):
    """Return (row, first column, last column) of every stretch of marked pixels, row by row."""
    edges = np.diff(np.pad(dark, ((0, 0), (1, 1))).astype(np.int8), axis=1)
    rows, first = np.nonzero(edges == 1)
    return rows, first, np.nonzero(edges == -1)[1] - 1


def _straight_line(rows, columns):
    """Return (slope, start) of the line most points lie on, so stray specks are ignored."""
    picked = np.arange(0, len(rows), max(1, len(rows) // 24))
    first, last = np.meshgrid(picked, picked)
    apart = rows[last] - rows[first] >= 10
    first, last = first[apart], last[apart]
    if first.size == 0:
        return None
    slopes = (columns[last] - columns[first]) / (rows[last] - rows[first])
    starts = columns[first] - slopes * rows[first]
    on_line = np.abs(slopes[:, None] * rows + starts[:, None] - columns) <= 2.5      # px
    best = on_line[int(on_line.sum(axis=1).argmax())]
    return np.polyfit(rows[best], columns[best], 1) if best.sum() >= 8 else None



# Measured on the real floor, 24 Dec 2026. Tape: 1.8 cm wide and 31 % as bright as the floor beside it
# (at most 61 %). Tile joint: .6 cm and 77 %. A line has to pass both, by its middle value.
MIN_TAPE_WIDTH, MAX_TAPE_BRIGHTNESS = 0.006, 0.68


def _one_tape(dark, roi_top, image_center, camera, lane_width_m, ahead_m, last, grayscale=None, two_lanes=False, reach=0.12):
    """Read the lane from the clearest tape, also when the other one has left the picture.

    last: (offset, heading) of the lane a moment ago. It tells whether this is the left or the
    right tape. With two lanes the three tapes are all one lane apart, so each of them tells where that
    lane is, also when the car has moved over to the other one. grayscale: the same rows, to tell tape from tile joints. ahead_m: how far in front of the lens the offset is read, as with two tapes.
    reach: how far the lane may have moved since last.
    """
    hfov, pitch, camera_height = camera
    focal = (2.0 * image_center + 1.0) / (2.0 * math.tan(hfov / 2.0))
    middle = (roi_top + len(dark) - 1) / 2.0
    rows, first, last_column = _runs(dark[::4])
    rows, size = 4 * rows, last_column - first + 1
    down = (roi_top + rows - middle) / focal
    depth = camera_height / (math.sin(pitch) + down * math.cos(pitch) + 1e-12)
    # As thick as tape: the dark specks of a granite floor are thinner. There are thousands, so they go first.
    keep = ((0.0 < depth) & (depth < 1.5) & (size * depth / focal < 0.05) & (size * depth / focal >= 0.008)
            & (first > 0) & (last_column < dark.shape[1] - 1))
    rows, first, last_column, size, down, depth = (v[keep] for v in (rows, first, last_column, size, down, depth))
    share = [0.0 if grayscale is None else grayscale[r, a:b + 1].min() / max(1.0, np.median(grayscale[r, max(0, a - 45):b + 46]))
             for r, a, b in zip(rows, first, last_column)]       # its darkness beside the floor's
    points, best = np.column_stack((depth * (math.cos(pitch) - down * math.sin(pitch)),
                                    (image_center - (first + last_column) / 2.0) * depth / focal, size * depth / focal, share)), {}
    for _ in range(3 if grayscale is None else 6):      # a tile joint may be the longest line
        if len(points) < 10:
            break
        first, second = np.triu_indices(len(points[::max(1, len(points) // 40)]), 1)
        some = points[::max(1, len(points) // 40)]
        apart = np.abs(some[second, 0] - some[first, 0]) > 0.08
        first, second = first[apart], second[apart]
        if not first.size:
            break
        slope = (some[second, 1] - some[first, 1]) / (some[second, 0] - some[first, 0])
        start = some[first, 1] - slope * some[first, 0]
        near = np.abs(slope[:, None] * points[:, 0] + start[:, None] - points[:, 1]) < 0.012
        near = near[int(near.sum(axis=1).argmax())]
        if near.sum() < 10:
            break
        slope, start = np.polyfit(points[near, 0], points[near, 1], 1)
        heading = math.atan(slope)
        if grayscale is not None and (np.median(points[near, 2]) < MIN_TAPE_WIDTH
                                      or np.median(points[near, 3]) > MAX_TAPE_BRIGHTNESS):
            points = points[~near]      # a tile joint or a shadow
            continue
        for side in (1, -1):            # left tape, right tape
            offset = slope * ahead_m + start - side * lane_width_m / 2.0 / math.cos(heading)
            if two_lanes:
                step = lane_width_m / math.cos(heading)
                offset += step * round((last[0] - offset) / step)
                side = 1 if slope * ahead_m + start > 0 else -1     # the tapes on each side of the car
            wrong = max(abs(offset - last[0]) / reach, abs(heading - last[1]) / (0.35 * reach / 0.12))
            if wrong < 1.0 and (side not in best or wrong < best[side][0]):
                best[side] = wrong, float(offset), heading
        points = points[~near]
    if not best:
        return None
    # Both tapes: their mean. Each alone is a few degrees off, in opposite directions.
    return tuple(sum(tape[i] for tape in best.values()) / len(best) for i in (1, 2))


def _neighbour_contrast(grayscale, rows, centers, widths, side, widening):
    """How much darker than the floor a tape is, one lane width beside this lane (0 to 1).

    The far tape is too thin and pale to find row by row in a poor picture. This lane shows
    where it must be, so the picture is averaged along that line. side: -1 left, 1 right.
    widening: how many pixels wider a lane gets with each row down, from the camera's mount.
    """
    if len(rows) < 10:
        return 0.0
    rows, centers, widths = (np.asarray(v, np.float64) for v in (rows, centers, widths))
    left = _straight_line(rows, centers - widths / 2.0)
    right = _straight_line(rows, centers + widths / 2.0)
    if (left is None or right is None
            or abs((right[0] - left[0]) / widening - 1.0) > 0.15):
        return 0.0
    height, width = grayscale.shape
    row = np.arange(height)
    lane = np.polyval(right - left, row)
    place = np.polyval(left if side < 0 else right, row) + side * lane
    reach = 0.35      # lane widths; a crooked camera moves the tape
    seen = (lane >= 70) & (place - reach * lane >= 0) & (place + reach * lane <= width - 1)
    if seen.sum() < 8:
        return 0.0
    across = np.linspace(-reach, reach, 61)
    columns = (place[seen][:, None] + across * lane[seen][:, None]).astype(np.float32)
    strip = cv2.remap(grayscale, columns,
                      np.repeat(row[seen][:, None], 61, axis=1).astype(np.float32),
                      cv2.INTER_LINEAR).astype(np.float32)
    strip /= np.maximum(np.median(strip, axis=1, keepdims=True), 1.0)
    profile = np.convolve(strip.mean(axis=0), np.ones(3) / 3.0, 'valid')
    darkest = int(np.argmin(profile[5:-5])) + 5
    floor = np.median(np.r_[profile[:max(1, darkest - 5)], profile[darkest + 6:]])
    return float(floor - profile[darkest])


def _estimate_lanes(image, lane_width_m, roi_top_fraction, black_threshold,
                    min_line_width_px, max_lane_width_fraction, min_valid_rows, camera,
                    max_relative_brightness=0.0, min_neighbour_contrast=0.0,
                    lane_width_tolerance=0.0, dark=None):
    """Return estimates for the current, left-adjacent, and right-adjacent lanes.

    lane_width_tolerance: above 0, two tapes count as a lane only when they look as far apart
    as the camera's mount says they must, within this share. Reflections rarely do.
    """
    height, width = image.shape[:2]
    if height < 2 or width < 2:
        empty_lane = (False, 0.0, 0.0, 0.0)
        return empty_lane, empty_lane, empty_lane

    roi_top = int(height * roi_top_fraction)
    grayscale = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    dark_pixels = _find_tape(grayscale[roi_top:, :], black_threshold, max_relative_brightness) if dark is None else dark
    image_center = (width - 1) / 2.0
    min_separation = max(2 * min_line_width_px, int(width * 0.03))
    max_separation = width * max_lane_width_fraction
    max_line_width = max(min_line_width_px, int(width * 0.12))

    hfov, pitch, camera_height = camera
    horizon = (height - 1) / 2.0 - width / (2.0 * math.tan(hfov / 2.0)) * math.tan(pitch)
    widening = lane_width_m * math.cos(pitch) / camera_height      # px per row

    lane_rows = {'current': [], 'left': [], 'right': []}
    lane_centers = {'current': [], 'left': [], 'right': []}
    lane_widths = {'current': [], 'left': [], 'right': []}
    run_rows, first, last = _runs(dark_pixels)
    wide = (min_line_width_px <= last - first + 1) & (last - first + 1 <= max_line_width)
    run_rows, middles = run_rows[wide], (first[wide] + last[wide]) / 2.0
    ends = np.searchsorted(run_rows, np.arange(len(dark_pixels) + 1))
    for row_index in range(len(dark_pixels)):
        line_centers = middles[ends[row_index]:ends[row_index + 1]]
        if len(line_centers) < 2:
            continue

        pairs = []
        if lane_width_tolerance > 0.0:
            expected = widening * (roi_top + row_index - horizon)
            apart = line_centers - line_centers[:, None]
            for a, b in zip(*np.nonzero(np.abs(apart - expected) <= lane_width_tolerance * expected)):
                if b > a:
                    pairs.append(((line_centers[a] + line_centers[b]) / 2.0, apart[a, b]))
        else:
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

    if lane_width_tolerance > 0.0:      # drop the rows that do not lie on one straight lane
        for role, found in lane_rows.items():
            rows, centers = np.asarray(found, np.float64), np.asarray(lane_centers[role])
            line = _straight_line(rows, centers) if len(rows) else None
            keep = (np.abs(np.polyval(line, rows) - centers) <= 6.0 if line is not None      # px
                    else np.zeros(len(rows), bool))
            lane_rows[role] = rows[keep]
            lane_centers[role] = centers[keep]
            lane_widths[role] = np.asarray(lane_widths[role])[keep]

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
            camera,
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
            elif min_neighbour_contrast > 0.0:
                side = -1 if role == 'left' else 1
                contrast = _neighbour_contrast(
                    grayscale, lane_rows['current'], lane_centers['current'],
                    lane_widths['current'], side,
                    widening)
                if contrast >= min_neighbour_contrast:
                    estimates[role] = (
                        True,
                        estimates['current'][1] - side * lane_width_m,
                        estimates['current'][2],
                        min(1.0, contrast),
                    )
    return estimates['current'], estimates['left'], estimates['right']


def _estimate_lane(image, lane_width_m, roi_top_fraction, black_threshold,
                   min_line_width_px, max_lane_width_fraction, min_valid_rows, camera):
    """Return the current-lane estimate for existing callers."""
    return _estimate_lanes(
        image,
        lane_width_m,
        roi_top_fraction,
        black_threshold,
        min_line_width_px,
        max_lane_width_fraction,
        min_valid_rows,
        camera,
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
        self.declare_parameter('min_neighbour_contrast', 0.0)
        self.lane_width_tolerance = self.declare_parameter('lane_width_tolerance', 0.0).value
        # Above 0: go on with one tape. How far in front of the lens the offset is read (m).
        self.one_tape_ahead = self.declare_parameter('one_tape_ahead_m', 0.0).value
        self.two_lanes = self.declare_parameter('two_lanes', False).value       # Task 2: three tapes
        self.last_lane = None       # when, offset, heading
        self.declare_parameter('min_line_width_px')
        self.declare_parameter('max_lane_width_fraction')
        self.declare_parameter('min_valid_rows')
        # The camera is described once, for the simulated and the real car alike.
        with open(os.path.join(get_package_share_directory('description'),
                               'config', 'robot_params.yaml')) as file:
            mount = camera_mount(yaml.safe_load(file))
        self.camera = tuple(
            self.declare_parameter(name, value).value for name, value in zip(
                ('camera_hfov_rad', 'camera_pitch_rad', 'camera_height_m'), mount))

        self.lane_width_m = self.get_parameter('lane_width_m').value
        self.roi_top_fraction = self.get_parameter('roi_top_fraction').value
        self.black_threshold = self.get_parameter('black_threshold').value
        self.max_relative_brightness = self.get_parameter('max_relative_brightness').value
        self.min_neighbour_contrast = self.get_parameter('min_neighbour_contrast').value
        self.min_line_width_px = self.get_parameter('min_line_width_px').value
        self.max_lane_width_fraction = self.get_parameter(
            'max_lane_width_fraction').value
        self.min_valid_rows = self.get_parameter('min_valid_rows').value
        self._validate_parameters()
        self.add_on_set_parameters_callback(self._on_calibration)

        self.bridge = CvBridge()
        image_topic = self.get_parameter('image_topic').value
        lane_info_topic = self.get_parameter('lane_info_topic').value
        self.publisher = self.create_publisher(LaneInfo, lane_info_topic, 10)
        self.subscription = self.create_subscription(
            Image, image_topic, self._on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))     # only the newest picture: waiting ones make the car steer late

    def _on_calibration(self, parameters):
        """The camera was calibrated while driving programs run: car_tests_node sends the new tilt."""
        new = {p.name: p.value for p in parameters}
        self.camera = (self.camera[0], new.get('camera_pitch_rad', self.camera[1]), self.camera[2])
        self.roi_top_fraction = new.get('roi_top_fraction', self.roi_top_fraction)
        self.two_lanes = new.get('two_lanes', self.two_lanes)
        self.last_lane = None       # find the lane again
        return SetParametersResult(successful=True)

    def _validate_parameters(self):
        if self.lane_width_m <= 0.0:
            raise ValueError('lane_width_m must be positive')
        if not 0.0 <= self.roi_top_fraction < 1.0:
            raise ValueError('roi_top_fraction must be in [0.0, 1.0)')
        if not 0 <= self.black_threshold <= 255:
            raise ValueError('black_threshold must be in [0, 255]')
        if not 0.0 <= self.max_relative_brightness < 1.0:
            raise ValueError('max_relative_brightness must be in [0.0, 1.0)')
        if not 0.0 <= self.min_neighbour_contrast < 1.0:
            raise ValueError('min_neighbour_contrast must be in [0.0, 1.0)')
        if not 0.0 <= self.lane_width_tolerance < 1.0:
            raise ValueError('lane_width_tolerance must be in [0.0, 1.0)')
        if self.min_line_width_px < 1:
            raise ValueError('min_line_width_px must be positive')
        if not 0.0 < self.max_lane_width_fraction <= 1.0:
            raise ValueError('max_lane_width_fraction must be in (0.0, 1.0]')
        hfov, pitch, height = self.camera
        if not (0.0 < hfov < math.pi and abs(pitch) < math.pi / 2.0 and height > 0.0):
            raise ValueError('the camera view, tilt or height is impossible')
        if self.min_valid_rows < 1:
            raise ValueError('min_valid_rows must be positive')

    def _on_image(self, image_msg):
        try:
            image = self.bridge.imgmsg_to_cv2(image_msg, desired_encoding='bgr8')
        except CvBridgeError as error:
            self.get_logger().warning(f'Unable to convert camera image: {error}')
            return

        top = int(image.shape[0] * self.roi_top_fraction)
        strip = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)[top:]
        dark = _find_tape(strip, self.black_threshold, self.max_relative_brightness)
        current_lane, left_lane, right_lane = _estimate_lanes(
            image,
            self.lane_width_m,
            self.roi_top_fraction,
            self.black_threshold,
            self.min_line_width_px,
            self.max_lane_width_fraction,
            self.min_valid_rows,
            self.camera,
            self.max_relative_brightness,
            self.min_neighbour_contrast,
            self.lane_width_tolerance,
            dark,
        )
        now = image_msg.header.stamp.sec + image_msg.header.stamp.nanosec * 1e-9
        recent = self.last_lane is not None and 0.0 <= now - self.last_lane[0] < 1.0
        if self.one_tape_ahead > 0.0 and (recent or current_lane[0]):
            # A line along one tape gives the direction far better than the few rows where
            # both tapes show, and it still works when the other tape has left the picture.
            found = _one_tape(
                dark, top, (image.shape[1] - 1) / 2.0, self.camera, self.lane_width_m,
                self.one_tape_ahead, self.last_lane[1:] if recent else current_lane[1:3], strip, self.two_lanes,
                # After a missed picture the car has moved on. Under half a lane, or it could be the other tape
                min(0.19, 0.12 + 0.4 * (now - self.last_lane[0])) if recent else 0.12)
            # No line that is dark and wide enough: no lane. Better blind for a moment than following a joint.
            current_lane = (True, *found, max(0.6, current_lane[3])) if found else (False, 0.0, 0.0, 0.0)
        if current_lane[0]:
            self.last_lane = now, *current_lane[1:3]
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
