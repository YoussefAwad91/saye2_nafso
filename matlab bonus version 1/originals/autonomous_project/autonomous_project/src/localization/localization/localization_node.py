"""Estimate planar odometry from wheel encoders and an IMU."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from kinematics.diff_drive import DifferentialDrive
from localization.imu_utils import orientation_covariance_unavailable
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster


class LocalizationNode(Node):
    """Integrate encoder motion and use the IMU for heading estimation."""

    def __init__(self):
        super().__init__('localization_node')
        self.declare_parameter('joint_states_topic')
        self.declare_parameter('imu_topic')
        self.declare_parameter('odometry_topic')
        self.declare_parameter('odom_frame')
        self.declare_parameter('base_frame')
        self.declare_parameter('left_wheel_joint')
        self.declare_parameter('right_wheel_joint')
        self.declare_parameter('wheel_radius_m')
        self.declare_parameter('wheel_track_m')
        self.declare_parameter('update_rate_hz')
        self.declare_parameter('sensor_timeout_sec')

        self.left_joint = self.get_parameter('left_wheel_joint').value
        self.right_joint = self.get_parameter('right_wheel_joint').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        wheel_radius = float(self.get_parameter('wheel_radius_m').value)
        wheel_track = float(self.get_parameter('wheel_track_m').value)
        update_rate = float(self.get_parameter('update_rate_hz').value)
        self.sensor_timeout = float(
            self.get_parameter('sensor_timeout_sec').value)
        if (not math.isfinite(wheel_radius) or wheel_radius <= 0.0
                or not math.isfinite(wheel_track) or wheel_track <= 0.0
                or not math.isfinite(update_rate) or update_rate <= 0.0
                or not math.isfinite(self.sensor_timeout)
                or self.sensor_timeout <= 0.0):
            raise ValueError(
                'wheel dimensions, update_rate_hz and sensor_timeout_sec '
                'must be positive')

        self.drive = DifferentialDrive(wheel_radius, wheel_track)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.wheel_speeds = None
        self.wheel_state_time = None
        self.previous_wheel_positions = None
        self.previous_position_time = None
        self.imu_yaw = None
        self.imu_angular_speed = None
        self.imu_time = None
        self.previous_update_time = None

        self.publisher = self.create_publisher(
            Odometry, self.get_parameter('odometry_topic').value, 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            JointState, self.get_parameter('joint_states_topic').value,
            self._on_joint_states, 10)
        self.create_subscription(
            Imu, self.get_parameter('imu_topic').value, self._on_imu, 10)
        self.create_timer(1.0 / update_rate, self._publish_odometry)

    def _on_joint_states(self, message):
        try:
            left_index = message.name.index(self.left_joint)
            right_index = message.name.index(self.right_joint)
        except ValueError:
            self.get_logger().error(
                'JointState is missing configured left/right wheel joints')
            return

        now = self.get_clock().now()
        sample_time = self._message_time(message.header.stamp, now)
        if (len(message.velocity) > max(left_index, right_index)
                and math.isfinite(message.velocity[left_index])
                and math.isfinite(message.velocity[right_index])):
            self.wheel_speeds = (
                message.velocity[left_index], message.velocity[right_index])
        elif len(message.position) > max(left_index, right_index):
            positions = (
                message.position[left_index], message.position[right_index])
            if not all(math.isfinite(value) for value in positions):
                self.get_logger().error(
                    'Ignoring non-finite wheel encoder positions')
                return
            if (self.previous_wheel_positions is not None
                    and self.previous_position_time is not None):
                elapsed = (sample_time - self.previous_position_time).nanoseconds
                if elapsed > 0:
                    dt = elapsed / 1_000_000_000.0
                    self.wheel_speeds = (
                        self._angle_difference(
                            positions[0], self.previous_wheel_positions[0]) / dt,
                        self._angle_difference(
                            positions[1], self.previous_wheel_positions[1]) / dt,
                    )
            self.previous_wheel_positions = positions
            self.previous_position_time = sample_time
        else:
            self.get_logger().error(
                'JointState must contain wheel velocities or positions')
            return

        self.wheel_state_time = now

    def _on_imu(self, message):
        now = self.get_clock().now()
        orientation = message.orientation
        quaternion_norm = math.sqrt(
            orientation.x ** 2 + orientation.y ** 2
            + orientation.z ** 2 + orientation.w ** 2)
        orientation_unavailable = orientation_covariance_unavailable(
            message.orientation_covariance)
        if (not orientation_unavailable and quaternion_norm > 1e-9
                and math.isfinite(quaternion_norm)):
            qx = orientation.x / quaternion_norm
            qy = orientation.y / quaternion_norm
            qz = orientation.z / quaternion_norm
            qw = orientation.w / quaternion_norm
            self.imu_yaw = math.atan2(
                2.0 * (qw * qz + qx * qy),
                1.0 - 2.0 * (qy ** 2 + qz ** 2),
            )
        else:
            self.imu_yaw = None

        angular_speed = message.angular_velocity.z
        self.imu_angular_speed = (
            angular_speed if math.isfinite(angular_speed) else None)
        self.imu_time = now

    def _publish_odometry(self):
        if self.wheel_speeds is None or self.wheel_state_time is None:
            return

        now = self.get_clock().now()
        if self.previous_update_time is None:
            self.previous_update_time = now
            self._publish_state(now, 0.0, 0.0)
            return

        elapsed = (now - self.previous_update_time).nanoseconds
        self.previous_update_time = now
        if elapsed <= 0:
            return
        dt = elapsed / 1_000_000_000.0
        wheel_state_age = (now - self.wheel_state_time).nanoseconds / 1e9
        wheel_left, wheel_right = self.wheel_speeds
        if wheel_state_age > self.sensor_timeout:
            wheel_left = 0.0
            wheel_right = 0.0

        encoder_omega = (
            self.drive.r / self.drive.L * (wheel_right - wheel_left))
        imu_fresh = (
            self.imu_time is not None
            and (now - self.imu_time).nanoseconds / 1e9
            <= self.sensor_timeout)
        if imu_fresh and self.imu_yaw is not None:
            next_yaw = self.imu_yaw
            angular_speed = self.imu_angular_speed or 0.0
        else:
            angular_speed = (
                self.imu_angular_speed
                if imu_fresh and self.imu_angular_speed is not None
                else encoder_omega)
            next_yaw = self._wrap_angle(
                self.yaw + angular_speed * dt)

        midpoint_yaw = self._wrap_angle(
            self.yaw + 0.5 * self._wrap_angle(next_yaw - self.yaw))
        global_vx, global_vy, _ = self.drive.forward_kinematics(
            wheel_left, wheel_right, midpoint_yaw)
        self.x += global_vx * dt
        self.y += global_vy * dt
        self.yaw = next_yaw
        self._publish_state(now, global_vx, global_vy, angular_speed)

    def _publish_state(self, now, vx, vy, angular_speed=0.0):
        odometry = Odometry()
        odometry.header.stamp = now.to_msg()
        odometry.header.frame_id = self.odom_frame
        odometry.child_frame_id = self.base_frame
        odometry.pose.pose.position.x = self.x
        odometry.pose.pose.position.y = self.y
        odometry.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odometry.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        odometry.twist.twist.linear.x = (
            vx * math.cos(self.yaw) + vy * math.sin(self.yaw))
        odometry.twist.twist.angular.z = angular_speed
        odometry.pose.covariance[0] = 0.01
        odometry.pose.covariance[7] = 0.01
        odometry.pose.covariance[35] = 0.02
        odometry.twist.covariance[0] = 0.02
        odometry.twist.covariance[35] = 0.05
        self.publisher.publish(odometry)

        transform = TransformStamped()
        transform.header = odometry.header
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation = odometry.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    @staticmethod
    def _message_time(stamp, fallback):
        if stamp.sec == 0 and stamp.nanosec == 0:
            return fallback
        return Time(
            nanoseconds=stamp.sec * 1_000_000_000 + stamp.nanosec,
            clock_type=fallback.clock_type,
        )

    @staticmethod
    def _angle_difference(current, previous):
        return math.atan2(
            math.sin(current - previous), math.cos(current - previous))

    @staticmethod
    def _wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
