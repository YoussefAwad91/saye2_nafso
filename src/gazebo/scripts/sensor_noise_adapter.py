#!/usr/bin/env python3
"""Seeded encoder/gyro simulation; raw truth signals never reach navigation."""
import copy
import math
import random
import signal
from harsh_model import traction
import sensor_errors

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState


class SensorNoiseAdapter(Node):
    def __init__(self):
        super().__init__('sensor_noise_adapter')
        for name, value in [('seed', 21), ('noisy', True), ('harsh', False), ('all_sensors', False), ('encoder_cpr', 453.2),
                            ('gyro_noise_std', .001), ('gyro_bias_std', .003), ('wheel_calibration_error', .005)]:
            self.declare_parameter(name, value)
        self.seed = self.get_parameter('seed').value
        self.noisy = self.get_parameter('noisy').value
        self.cpr = float(self.get_parameter('encoder_cpr').value)
        if not math.isfinite(self.cpr) or self.cpr <= 0:
            raise ValueError('encoder_cpr must be positive')
        self.all_sensors = self.get_parameter('all_sensors').value
        self.gyro_std = sensor_errors.GYRO_NOISE if self.all_sensors else float(self.get_parameter('gyro_noise_std').value)
        self.bias_std = float(self.get_parameter('gyro_bias_std').value)
        if min(self.gyro_std, self.bias_std) < 0:
            raise ValueError('sensor standard deviations must be nonnegative')
        self.reset()
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.create_subscription(JointState, 'simulation/raw_joint_states', self.wheels, 10)
        self.create_subscription(Imu, 'simulation/raw_imu', self.imu, qos_profile_sensor_data)

    def reset(self):
        self.rng = random.Random(self.seed + 1009)
        self.errors = sensor_errors.motion_errors(self.seed)     # used by the 'sensors' option only
        self.accel_rng = random.Random(self.seed + 4001)
        self.bias = self.rng.gauss(0, self.bias_std) if self.noisy else 0.
        self.slip_previous = None
        self.slip_angles = None
        self.previous = None
        self.imu_time = None

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def wheels(self, msg):
        t = self.stamp(msg)
        if self.previous is not None and t < self.previous[0] - .5:
            self.reset()
        if self.previous is not None and t-self.previous[0] < .0199:
            return
        if len(msg.position) != len(msg.name) or not all(map(math.isfinite, msg.position)):
            return
        if self.get_parameter('harsh').value:
            # Effective slip proxy: encoder rotation exceeds ground rolling rotation.
            actual = list(msg.position)
            if self.slip_previous is None:
                self.slip_angles = actual[:]
            else:
                sides = {'left_wheel_joint': 0, 'right_wheel_joint': 1}
                angles = []
                for name, a, b, c in zip(msg.name, self.slip_angles, actual, self.slip_previous):
                    scale = traction(self.seed, t, sides[name]) if name in sides else 1.
                    angles.append(a + (b-c)/scale)
                self.slip_angles = angles
            self.slip_previous = actual
            msg = copy.deepcopy(msg)
            msg.position = self.slip_angles[:]
        out = copy.deepcopy(msg)
        if not self.noisy:
            self.joint_pub.publish(out)
            self.previous = (t, list(msg.position))
            return
        q = 2 * math.pi / self.cpr
        positions = []
        for name, angle in zip(msg.name, msg.position):
            error = self.get_parameter('wheel_calibration_error').value
            scale = 1+error if name == 'left_wheel_joint' else 1-error
            if self.all_sensors:
                scale = self.errors.get(name, 1.)
            positions.append(round(angle * scale / q) * q)
        if self.previous is None:
            self.previous = (t, positions)
            return
        dt = t - self.previous[0]
        out.position = positions
        out.velocity = [(a-b)/dt for a,b in zip(positions, self.previous[1])]
        self.previous = (t, positions)
        self.joint_pub.publish(out)

    def imu(self, msg):
        t = self.stamp(msg)
        if self.imu_time is not None and t < self.imu_time - .5:
            self.reset()
        if self.imu_time is not None and t <= self.imu_time:
            return
        self.imu_time = t
        if not math.isfinite(msg.angular_velocity.z):
            return
        out = copy.deepcopy(msg)
        out.orientation_covariance[0] = -1.0  # MPU6050 supplies no absolute yaw.
        out.angular_velocity.z += self.bias + (self.rng.gauss(0, self.gyro_std) if self.noisy else 0.)
        if self.all_sensors:
            out.angular_velocity.z += self.errors['gyro_drift'] * t
            out.linear_acceleration.x += (self.errors['accel_offset'] + self.errors['accel_drift'] * t
                                          + self.accel_rng.gauss(0, sensor_errors.ACCEL_NOISE))
        out.angular_velocity_covariance[8] = max(self.gyro_std**2, 1e-8)
        self.imu_pub.publish(out)


def main():
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SensorNoiseAdapter()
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
