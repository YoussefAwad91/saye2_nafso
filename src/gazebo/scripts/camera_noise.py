#!/usr/bin/env python3
"""Spoils each camera picture in the 'sensors' noise option, before the lane detector sees it."""
import signal

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from sensor_errors import BLUR_PX, PictureErrors


class CameraNoise(Node):
    def __init__(self):
        super().__init__('camera_noise')
        self.declare_parameter('seed', 21)
        self.declare_parameter('blur_px', BLUR_PX)
        self.errors = None
        self.publisher = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.create_subscription(Image, 'simulation/raw_camera', self.picture, qos_profile_sensor_data)

    def picture(self, msg):
        if self.errors is None:
            self.errors = PictureErrors(self.get_parameter('seed').value, msg.width, msg.height, self.get_parameter('blur_px').value)
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        msg.data = self.errors(picture, t).tobytes()
        msg.step = 3 * msg.width
        self.publisher.publish(msg)


def main():
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CameraNoise()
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
