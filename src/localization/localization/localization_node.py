"""Source-stamped encoder/gyro fusion; truth and IMU orientation are unused."""
import copy
import math
import heapq
import itertools
import signal
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TransformStamped
from localization.planar_filter import PlanarFilter
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster


class LocalizationNode(Node):
    def __init__(self):
        super().__init__('localization_node')
        defaults = dict(joint_states_topic='joint_states', imu_topic='imu/data',
                        odometry_topic='localization/odom', odom_frame='odom',
                        base_frame='localization/base_link', left_wheel_joint='left_wheel_joint',
                        right_wheel_joint='right_wheel_joint', wheel_radius_m=.0435,
                        wheel_track_m=.177, update_rate_hz=50., sensor_timeout_sec=.3,
                        initial_x=.15, initial_y=0., initial_yaw=0., encoder_cpr=453.2,
                        position_from='filter',   # 'filter': wheels and gyro. 'wheels': wheels alone, works without a gyro
                        predict_to_now=False)     # True: move the newest estimate forward to this moment. For slow readings
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        if any(not math.isfinite(self.cfg[k]) or self.cfg[k] <= 0 for k in
               ['wheel_radius_m', 'wheel_track_m', 'update_rate_hz', 'sensor_timeout_sec', 'encoder_cpr']):
            raise ValueError('geometry, rates, timeout and CPR must be positive')
        if self.cfg['position_from'] not in ('filter', 'wheels'):
            raise ValueError("position_from must be 'filter' or 'wheels'")
        self.last_clock = self.get_clock().now().nanoseconds*1e-9
        self.pending = []
        self.sequence = itertools.count()
        self.reset()
        self.pub = self.create_publisher(Odometry, self.cfg['odometry_topic'], 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(JointState, self.cfg['joint_states_topic'], lambda msg: self.enqueue(msg, 'wheel'), 10)
        if 'gyro' in self.last:
            self.create_subscription(Imu, self.cfg['imu_topic'], lambda msg: self.enqueue(msg, 'gyro'), qos_profile_sensor_data)
        self.create_timer(1/self.cfg['update_rate_hz'], self.publish)

    def reset(self):
        self.filter = PlanarFilter(self.cfg['initial_x'], self.cfg['initial_y'], self.cfg['initial_yaw'])
        self.calibration_stamp = None
        self.gyro_calibration = []
        self.gyro_bias = None
        self.invalid = False
        self.last = {'wheel': None} if self.cfg['position_from'] == 'wheels' else {'wheel': None, 'gyro': None}
        self.pending = []

    def enqueue(self, msg, stream):
        now = self.get_clock().now().nanoseconds*1e-9
        if now < self.last_clock - .001:
            self.reset()
        self.last_clock = now
        t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if -.05 <= now-t <= self.cfg['sensor_timeout_sec']:
            heapq.heappush(self.pending, (t, next(self.sequence), stream, msg))

    def accept(self, msg, stream):
        now = self.get_clock().now().nanoseconds*1e-9
        if now < self.last_clock - .001:
            self.reset()
        self.last_clock = now
        t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if not -.05 <= now-t <= self.cfg['sensor_timeout_sec']:
            return None
        if self.last[stream] is not None and t <= self.last[stream]:
            return None
        if self.invalid:
            return None
        if self.filter.time is not None and t-self.filter.time > .5:
            self.invalid = True
            self.get_logger().error('Unobserved motion gap; localization stopped until simulation restart')
            return None
        if not self.filter.predict_to(t):
            return None
        self.last[stream] = t
        return t

    def wheels(self, msg):
        try:
            rates = [msg.velocity[msg.name.index(self.cfg[k])] for k in ['left_wheel_joint','right_wheel_joint']]
        except (ValueError, IndexError):
            return
        if not all(map(math.isfinite, rates)):
            return
        previous = self.last['wheel']
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if previous is not None and stamp <= previous:
            return
        alone = self.cfg['position_from'] == 'wheels'
        if alone:       # speeds that cover exactly the road between two readings, however late the readings come
            places = [msg.position[msg.name.index(self.cfg[k])] for k in ['left_wheel_joint', 'right_wheel_joint']]
            if previous is not None and stamp - previous < .5:
                rates = [(new - old) / (stamp - previous) for new, old in zip(places, self.places)]
            self.places = places
            self.set_motion(rates, stamp-previous if previous is not None else .02)
        if self.accept(msg, 'wheel') is not None and not alone:
            self.set_motion(rates, stamp-previous if previous is not None else .02)

    def set_motion(self, rates, dt):
        r, track = self.cfg['wheel_radius_m'], self.cfg['wheel_track_m']
        q = 2*math.pi*r/self.cfg['encoder_cpr']
        displacement_var = q*q/6
        self.filter.speed = r*(rates[0]+rates[1])/2
        self.filter.speed_var = displacement_var/(2*dt*dt) + .005**2
        omega_var = 2*displacement_var/(track*track*dt*dt) + .01**2
        turning = r*(rates[1]-rates[0])/track
        if self.cfg['position_from'] == 'wheels':
            self.filter.set_turning(turning, omega_var)
        else:
            self.filter.rate_update(turning, omega_var)

    def imu(self, msg):
        variance = msg.angular_velocity_covariance[8]
        if (not math.isfinite(msg.angular_velocity.z)
                or msg.angular_velocity_covariance[0] < 0
                or not math.isfinite(variance) or variance < 0):
            return
        if self.gyro_bias is None:
            # Motors remain stopped until localization publishes after calibration.
            if abs(self.filter.speed) > .005:
                self.gyro_calibration.clear()
                return
            t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            now = self.get_clock().now().nanoseconds*1e-9
            if not -.05 <= now-t <= self.cfg['sensor_timeout_sec']:
                return
            if self.calibration_stamp is not None and t <= self.calibration_stamp:
                return
            self.calibration_stamp = t
            self.gyro_calibration.append(msg.angular_velocity.z)
            if len(self.gyro_calibration) < 50:
                return
            self.gyro_bias = sum(self.gyro_calibration)/len(self.gyro_calibration)
            self.get_logger().info(f'Stationary gyro bias calibrated: {self.gyro_bias:.6f} rad/s')
        if self.accept(msg, 'gyro') is None:
            return
        self.filter.rate_update(msg.angular_velocity.z-self.gyro_bias, max(variance, 1e-6))

    def publish(self):
        now = self.get_clock().now().nanoseconds*1e-9
        if now < self.last_clock - .001:
            self.reset()
        self.last_clock = now
        # A 30ms reorder window handles asynchronous transport at 50/100Hz.
        while self.pending and self.pending[0][0] <= now-.03:
            _, _, stream, msg = heapq.heappop(self.pending)
            (self.wheels if stream == 'wheel' else self.imu)(msg)
        if self.invalid or any(t is None or not 0 <= now-t <= self.cfg['sensor_timeout_sec'] for t in self.last.values()):
            return
        out = Odometry()
        estimate = self.filter
        if self.cfg['predict_to_now']:
            estimate = copy.deepcopy(self.filter)
            estimate.predict_to(now)
        t = estimate.time
        out.header.stamp.sec = int(t)
        out.header.stamp.nanosec = int((t-int(t))*1e9)
        out.header.frame_id = self.cfg['odom_frame']
        out.child_frame_id = self.cfg['base_frame']
        x,y,yaw,omega = estimate.state[:4]
        out.pose.pose.position.x, out.pose.pose.position.y = float(x), float(y)
        out.pose.pose.orientation.z = math.sin(yaw/2)
        out.pose.pose.orientation.w = math.cos(yaw/2)
        out.twist.twist.linear.x = estimate.speed
        out.twist.twist.angular.z = float(omega)
        for i, ri in enumerate([0,1,5]):
            for j, rj in enumerate([0,1,5]):
                out.pose.covariance[ri*6+rj] = float(estimate.P[i,j])
        for i in [2,3,4]:
            out.pose.covariance[i*6+i] = 1e6
            out.twist.covariance[i*6+i] = 1e6
        out.twist.covariance[0] = estimate.speed_var
        out.twist.covariance[35] = float(estimate.P[3,3])
        self.pub.publish(out)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = out.header, out.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation = out.pose.pose.orientation
        self.tf.sendTransform(tf)


def main(args=None):
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LocalizationNode()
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
