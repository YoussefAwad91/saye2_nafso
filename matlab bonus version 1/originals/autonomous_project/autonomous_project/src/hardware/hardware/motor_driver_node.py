"""MotorDriverNode: TODO describe what this node does."""

import rclpy
from rclpy.node import Node


class MotorDriverNode(Node):
    def __init__(self):
        super().__init__('motor_driver_node')
        # TODO: declare parameters, create subscribers/publishers/timers here


def main(args=None):
    rclpy.init(args=args)
    node = MotorDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
