"""Publish forward obstacle detections from the ultrasonic range sensor."""

import math
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from interfaces.msg import ObstacleInfo
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range


def _interpret_range(distance, min_range, max_range, detection_range):
    """Return whether a valid range is within detection range and its distance."""
    valid = math.isfinite(distance) and min_range <= distance <= max_range
    return (
        valid and distance <= detection_range,
        float(distance) if valid else float('inf'),
    )


class ObstacleDetectorNode(Node):
    """Convert ultrasonic range readings into obstacle detections."""

    def __init__(self):
        super().__init__('obstacle_detector_node')
        self.declare_parameter('range_topic')
        self.declare_parameter('obstacle_info_topic')
        self.declare_parameter('detection_range_m')
        self.detection_range_m = self.get_parameter('detection_range_m').value
        if self.detection_range_m <= 0.0:
            raise ValueError('detection_range_m must be positive')

        range_topic = self.get_parameter('range_topic').value
        obstacle_info_topic = self.get_parameter('obstacle_info_topic').value
        self.publisher = self.create_publisher(ObstacleInfo, obstacle_info_topic, 10)
        self.subscription = self.create_subscription(
            Range, range_topic, self._on_range, qos_profile_sensor_data)

    def _on_range(self, range_msg):
        detected, distance = _interpret_range(
            float(range_msg.range),
            range_msg.min_range,
            range_msg.max_range,
            self.detection_range_m,
        )

        obstacle_info = ObstacleInfo()
        obstacle_info.header = range_msg.header
        obstacle_info.detected = detected
        # Preserve invalid status; +inf means a valid clear/out-of-range return.
        obstacle_info.distance = float('nan') if math.isnan(range_msg.range) else distance
        self.publisher.publish(obstacle_info)


def main(args=None):
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ObstacleDetectorNode()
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
