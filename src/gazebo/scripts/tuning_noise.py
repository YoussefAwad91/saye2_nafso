#!/usr/bin/env python3
"""Harsh-only command transport and camera forwarding; vision stays unchanged."""
import copy
import math
from collections import deque
import signal
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Image
from std_msgs.msg import Bool
from harsh_model import scenario, traction, delay


class HarshTransport(Node):

    def __init__(self):
        super().__init__('harsh_transport')
        self.declare_parameter('seed', 21)
        self.seed = self.get_parameter('seed').value
        self.model = scenario(self.seed)
        self.queue = deque()
        self.index = 0
        self.frame_slot = None
        self.stopped = True
        self.resume_after = 0.0
        self.command_pub = self.create_publisher(JointState, 'simulation/delayed_wheel_commands', 10)
        self.camera_pub = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.create_subscription(JointState, 'wheel_commands', self.command, 10)
        self.create_subscription(Image, 'simulation/raw_camera', self.image, qos_profile_sensor_data)
        self.create_subscription(Bool, 'mission_stop', self.stop, 10)
        self.create_timer(0.01, self.drain)
        self.get_logger().info(f'Harsh scenario seed={self.seed}: {self.model}; slip is an effective encoder/ground-speed proxy')

    def command(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-09
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-09
        if len(msg.velocity) != 2 or not all((math.isfinite(v) for v in msg.velocity)):
            self.stop(Bool(data=True))
            return
        if all((abs(v) < 1e-12 for v in msg.velocity)):
            self.queue.clear()
            self.resume_after = now
            self.command_pub.publish(msg)
            return
        if self.stopped or stamp <= self.resume_after or (not -0.05 <= now - stamp <= 0.4):
            return
        due = now + delay(self.seed, self.index)
        self.index += 1
        if self.queue:
            due = max(due, self.queue[-1][0])
        self.queue.append((due, copy.deepcopy(msg), stamp))

    def stop(self, msg):
        if self.stopped or msg.data:
            self.resume_after = self.get_clock().now().nanoseconds * 1e-09
        self.stopped = msg.data
        if self.stopped:
            self.queue.clear()
            zero = JointState()
            zero.name = ['left_wheel_joint', 'right_wheel_joint']
            zero.velocity = [0.0, 0.0]
            self.command_pub.publish(zero)

    def drain(self):
        now = self.get_clock().now().nanoseconds * 1e-09
        while self.queue and self.queue[0][0] <= now:
            _, msg, created = self.queue.popleft()
            if self.stopped or now - created > 0.4:
                continue
            msg.velocity = [v * self.model['motor_scales'][i] * traction(self.seed, now, i) for i,
                            v in enumerate(msg.velocity)]
            self.command_pub.publish(msg)

    def image(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-09
        slot = int(t * self.model['camera_fps'])
        if slot != self.frame_slot:
            self.frame_slot = slot
            self.camera_pub.publish(msg)


def main():
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HarshTransport()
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
