#!/usr/bin/env python3
"""Holds each camera picture back for a moment, as on the real car: camera/image_raw to camera/late."""
from collections import deque
import random
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


class LateCamera(Node):
    def __init__(self):
        super().__init__('late_camera')
        self.late = self.declare_parameter('late_s', .14).value
        self.rng, self.waiting = random.Random(self.declare_parameter('seed', 21).value), deque()
        self.publisher = self.create_publisher(Image, 'camera/late', qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', self.picture, qos_profile_sensor_data)
        self.create_timer(.005, self.send)

    def picture(self, msg):
        taken = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.waiting.append((taken + self.late * self.rng.uniform(.6, 1.4), msg))      # sent in order, as taken

    def send(self):
        while self.waiting and self.get_clock().now().nanoseconds * 1e-9 >= self.waiting[0][0]:
            self.publisher.publish(self.waiting.popleft()[1])


def main():
    closing = []
    signal.signal(signal.SIGINT, lambda *_: closing.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LateCamera()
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
