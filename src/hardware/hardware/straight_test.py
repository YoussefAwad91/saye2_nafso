"""First test on the floor: drive straight for some metres without the camera, then stop and report.

It assumes the car starts facing along x, as car.launch.py does."""
import math
import signal

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class StraightTest(Node):
    def __init__(self):
        super().__init__('straight_test')
        self.distance = float(self.declare_parameter('distance_m', 1.).value)
        self.speed = float(self.declare_parameter('speed_mps', .25).value)
        self.start = self.pose = None
        self.done = False
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'localization/odom', self.on_pose, 10)
        self.create_timer(.05, self.step)

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = p.x, p.y, 2 * math.atan2(q.z, q.w), self.get_clock().now().nanoseconds * 1e-9

    def step(self):
        command = Twist()
        fresh = self.pose and self.get_clock().now().nanoseconds * 1e-9 - self.pose[3] < .3
        if fresh and not self.done:
            self.start = self.start or self.pose
            forward, left = self.pose[0] - self.start[0], self.pose[1] - self.start[1]
            if forward >= self.distance:
                self.done = True
                self.get_logger().info(f'DONE: the wheels say {forward:.2f} m forward, {100 * left:.1f} cm to the left, '
                                       f'turned {math.degrees(self.pose[2] - self.start[2]):.1f} degrees. Measure the real distance')
            else:
                command.linear.x = self.speed
                # Back to the line it started on, as far as the wheels can tell.
                command.angular.z = max(-.3, min(.3, -2. * (self.pose[2] - self.start[2]) - 2. * left))
        self.pub.publish(command)


def main(args=None):
    closing = []
    signal.signal(signal.SIGINT, lambda *_: closing.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = StraightTest()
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
