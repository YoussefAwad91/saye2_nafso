"""Split wheel JointState setpoints into Gazebo's per-joint command topics."""

import math
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


class WheelCommandBridgeNode(Node):
    """Publish each wheel's angular velocity for its Gazebo joint controller."""

    def __init__(self):
        super().__init__('wheel_command_bridge_node')
        self.declare_parameter('wheel_command_topic')
        self.declare_parameter('left_wheel_joint')
        self.declare_parameter('right_wheel_joint')
        self.declare_parameter('left_command_topic')
        self.declare_parameter('right_command_topic')

        self.left_joint = self.get_parameter('left_wheel_joint').value
        self.right_joint = self.get_parameter('right_wheel_joint').value
        self.left_publisher = self.create_publisher(
            Float64, self.get_parameter('left_command_topic').value, 10)
        self.right_publisher = self.create_publisher(
            Float64, self.get_parameter('right_command_topic').value, 10)
        self.create_subscription(
            JointState, self.get_parameter('wheel_command_topic').value,
            self._on_wheel_commands, 10)

    def _on_wheel_commands(self, message):
        try:
            left_index = message.name.index(self.left_joint)
            right_index = message.name.index(self.right_joint)
        except ValueError:
            self.get_logger().error(
                'Wheel command is missing a configured wheel joint')
            return

        if len(message.velocity) <= max(left_index, right_index):
            self.get_logger().error(
                'Wheel command is missing velocity setpoints')
            return
        left_speed = message.velocity[left_index]
        right_speed = message.velocity[right_index]
        if not math.isfinite(left_speed) or not math.isfinite(right_speed):
            self.get_logger().error(
                'Ignoring non-finite wheel velocity setpoints')
            return

        left_command = Float64()
        left_command.data = left_speed
        right_command = Float64()
        right_command.data = right_speed
        self.left_publisher.publish(left_command)
        self.right_publisher.publish(right_command)


def main(args=None):
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = WheelCommandBridgeNode()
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
