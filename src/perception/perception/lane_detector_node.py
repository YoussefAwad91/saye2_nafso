"""LaneDetectorNode: TODO describe what this node does."""

import rclpy
from rclpy.node import Node


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector_node')
        # TODO: declare parameters, create subscribers/publishers/timers here


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
