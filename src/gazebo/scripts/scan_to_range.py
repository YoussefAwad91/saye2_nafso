#!/usr/bin/env python3
"""Simulation adapter: /ultrasonic/scan (LaserScan) -> /ultrasonic/range (Range).

Gazebo has no ultrasonic sensor, so it is modelled as a narrow multi-ray lidar.
This node reduces the rays to one distance, exactly like a real ultrasonic sensor
reports, so that perception code sees the same message type in sim and on hardware.
Out-of-range follows REP-117: range = +inf when nothing is detected.
"""

import math
import random
import signal
from harsh_model import scenario

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class ScanToRange(Node):
    def __init__(self):
        super().__init__('ultrasonic_sim_adapter')
        self.declare_parameter('noisy', True)
        self.declare_parameter('harsh', False)
        self.declare_parameter('seed', 21)
        self.declare_parameter('invalid_probability', .03)
        self.declare_parameter('relative_noise_std', .04)
        self.declare_parameter('minimum_noise_std_m', .01)
        self.rng = random.Random(self.get_parameter('seed').value + 2017)
        self.noisy = self.get_parameter('noisy').value
        self.pub = self.create_publisher(Range, 'ultrasonic/range', 10)
        self.sub = self.create_subscription(
            LaserScan, 'ultrasonic/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg: LaserScan):
        valid = [r for r in msg.ranges
                 if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        out = Range()
        out.header = msg.header
        out.radiation_type = Range.INFRARED
        out.field_of_view = msg.angle_max - msg.angle_min
        out.min_range = msg.range_min
        harsh = self.get_parameter('harsh').value
        out.max_range = scenario(self.get_parameter('seed').value)['tof_cap_m'] if harsh else msg.range_max
        out.range = min(valid) if valid else float('inf')
        if out.range > out.max_range:
            out.range = float('inf')
        if self.noisy:
            if self.rng.random() < (.15 if harsh else self.get_parameter('invalid_probability').value):
                out.range = float('nan')
            elif math.isfinite(out.range):
                out.range = round((out.range + self.rng.gauss(0, max(self.get_parameter('minimum_noise_std_m').value, self.get_parameter('relative_noise_std').value*out.range))) * 1000) / 1000
                out.range = max(msg.range_min, min(out.max_range, out.range))
        self.pub.publish(out)


def main(args=None):
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ScanToRange()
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
