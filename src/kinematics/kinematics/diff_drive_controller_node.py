"""Convert body velocity commands to left and right wheel-speed setpoints."""

import math
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from kinematics.diff_drive import DifferentialDrive
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState


class DiffDriveControllerNode(Node):
    """Publish wheel angular-velocity setpoints for a differential drive."""

    def __init__(self):
        super().__init__('diff_drive_controller_node')
        self.declare_parameter('cmd_vel_topic')
        self.declare_parameter('odometry_topic')
        self.declare_parameter('wheel_command_topic')
        self.declare_parameter('left_wheel_joint')
        self.declare_parameter('right_wheel_joint')
        self.declare_parameter('wheel_radius_m')
        self.declare_parameter('wheel_track_m')
        self.declare_parameter('command_timeout_sec')

        self.left_joint = self.get_parameter('left_wheel_joint').value
        self.right_joint = self.get_parameter('right_wheel_joint').value
        wheel_radius = float(self.get_parameter('wheel_radius_m').value)
        wheel_track = float(self.get_parameter('wheel_track_m').value)
        self.command_timeout = float(
            self.get_parameter('command_timeout_sec').value)
        if (not math.isfinite(wheel_radius) or wheel_radius <= 0.0
                or not math.isfinite(wheel_track) or wheel_track <= 0.0
                or not math.isfinite(self.command_timeout)
                or self.command_timeout <= 0.0):
            raise ValueError(
                'wheel dimensions and command_timeout_sec must be positive')

        self.drive = DifferentialDrive(wheel_radius, wheel_track)
        self.yaw = None
        self.last_command_time = None
        self.command_active = False
        self.warned_missing_odometry = False

        self.publisher = self.create_publisher(
            JointState, self.get_parameter('wheel_command_topic').value, 10)
        self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value,
            self._on_command, 10)
        self.create_subscription(
            Odometry, self.get_parameter('odometry_topic').value,
            self._on_odometry, 10)
        self.create_timer(
            min(self.command_timeout / 2.0, 0.1), self._check_timeout)

    def _on_odometry(self, message):
        orientation = message.pose.pose.orientation
        self.yaw = math.atan2(
            2.0 * (orientation.w * orientation.z
                   + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )
        self.warned_missing_odometry = False

    def _on_command(self, message):
        self.last_command_time = self.get_clock().now()
        if self.yaw is None:
            if not self.warned_missing_odometry:
                self.get_logger().warning(
                    'No odometry heading received; publishing zero wheel '
                    'speeds')
                self.warned_missing_odometry = True
            self._publish_wheel_speeds(0.0, 0.0)
            self.command_active = False
            return

        body_values = (
            message.linear.x, message.linear.y, message.angular.z, self.yaw)
        if not all(math.isfinite(value) for value in body_values):
            self.get_logger().error(
                'Ignoring non-finite velocity command and stopping the wheels')
            self._publish_wheel_speeds(0.0, 0.0)
            self.command_active = False
            return

        cosine = math.cos(self.yaw)
        sine = math.sin(self.yaw)
        global_vx = message.linear.x * cosine - message.linear.y * sine
        global_vy = message.linear.x * sine + message.linear.y * cosine
        try:
            left_speed, right_speed = self.drive.inverse_kinematics(
                global_vx, global_vy, message.angular.z, self.yaw)
        except ValueError as error:
            self.get_logger().error(
                f'Invalid differential-drive command: {error}')
            self._publish_wheel_speeds(0.0, 0.0)
            self.command_active = False
            return

        self._publish_wheel_speeds(left_speed, right_speed)
        self.command_active = True

    def _check_timeout(self):
        if not self.command_active or self.last_command_time is None:
            return
        age = (self.get_clock().now() - self.last_command_time).nanoseconds
        if age >= self.command_timeout * 1_000_000_000:
            self._publish_wheel_speeds(0.0, 0.0)
            self.command_active = False
            self.get_logger().warning(
                'Velocity command timed out; stopping the wheels')

    def _publish_wheel_speeds(self, left_speed, right_speed):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [self.left_joint, self.right_joint]
        message.velocity = [left_speed, right_speed]
        self.publisher.publish(message)


def main(args=None):
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = DiffDriveControllerNode()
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
