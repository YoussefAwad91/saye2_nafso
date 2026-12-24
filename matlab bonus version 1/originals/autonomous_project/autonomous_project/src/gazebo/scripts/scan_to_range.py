#!/usr/bin/env python3
"""Simulation adapter: /ultrasonic/scan (LaserScan) -> /ultrasonic/range (Range).

Gazebo has no ultrasonic sensor, so it is modelled as a narrow multi-ray lidar.
This node reduces the rays to one distance, exactly like a real ultrasonic sensor
reports, so that perception code sees the same message type in sim and on hardware.
Out-of-range follows REP-117: range = +inf when nothing is detected.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class ScanToRange(Node):
    def __init__(self):
        super().__init__('ultrasonic_sim_adapter')
        self.pub = self.create_publisher(Range, 'ultrasonic/range', 10)
        self.sub = self.create_subscription(
            LaserScan, 'ultrasonic/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg: LaserScan):
        valid = [r for r in msg.ranges
                 if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        out = Range()
        out.header = msg.header
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = msg.angle_max - msg.angle_min
        out.min_range = msg.range_min
        out.max_range = msg.range_max
        out.range = min(valid) if valid else float('inf')
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanToRange()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
