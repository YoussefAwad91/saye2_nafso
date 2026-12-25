"""Choose an available adjacent lane when an obstacle blocks the current lane."""

import math
import signal

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from interfaces.msg import LaneInfo, ObstacleInfo
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Int8

from control.mission_logic import alternate_lane, obstacle_rearm_ready


class MissionManagerNode(Node):
    """Publish the active lane and switch once for each detected obstacle."""

    def __init__(self):
        super().__init__('mission_manager_node')
        self.declare_parameter('lane_info_topic')
        self.declare_parameter('obstacle_info_topic')
        self.declare_parameter('odom_topic')
        self.declare_parameter('target_lane_topic')
        self.declare_parameter('lane_change_active_topic')
        self.declare_parameter('start_lane')
        self.declare_parameter('min_adjacent_confidence')
        self.declare_parameter('clear_samples_required')
        self.declare_parameter('rearm_distance_m')
        self.declare_parameter('publish_rate_hz')

        start_lane = self.get_parameter('start_lane').value
        if start_lane not in ('right', 'left'):
            raise ValueError("start_lane must be either 'right' or 'left'")
        self.target_lane = 0 if start_lane == 'right' else 1
        self.min_adjacent_confidence = float(
            self.get_parameter('min_adjacent_confidence').value)
        self.clear_samples_required = int(
            self.get_parameter('clear_samples_required').value)
        self.rearm_distance = float(self.get_parameter('rearm_distance_m').value)
        publish_rate = float(self.get_parameter('publish_rate_hz').value)
        self._validate_parameters(publish_rate)

        self.declare_parameter('finish_x_m', 10.55)
        self.finish_x = float(self.get_parameter('finish_x_m').value)
        if not math.isfinite(self.finish_x) or not 10.5 <= self.finish_x <= 10.6:
            raise ValueError('finish_x_m must be finite and in [10.5, 10.6]')
        self.declare_parameter('required_switches', 0)
        self.required_switches = self.get_parameter('required_switches').value
        self.finished = False
        self.finish_by_distance = self.declare_parameter('finish_by_distance', False).value
        # Without a working distance sensor: change lane after these distances from the start line, at the axle.
        self.change_at = []
        if self.declare_parameter('change_lane_by_distance', False).value:
            self.change_at = list(self.declare_parameter('change_lane_at_m', [1.2, 5.0]).value)
        self.use_sensor = not self.change_at
        # The course has two lanes, so the free one is known. At a box it is often not in the picture yet.
        self.other_lane_known = self.declare_parameter('other_lane_known', False).value
        self.travelled = None      # start position plus the distance driven along the road
        self.road_yaw = 0.0        # the road's direction in the drifting estimate
        self.completed_switches = 0
        self.lane_stamp = None
        self.range_stamp = None
        self.odom_stamp = None
        self.valid_range_stamp = None    # the last reading that was not missing
        self.stop_pub = self.create_publisher(Bool, 'mission_stop', 10)
        self.finished_pub = self.create_publisher(Bool, 'mission_finished', 10)
        self.latest_lane_info = None
        self.obstacle_active = False
        self.obstacle_handled = False
        self.lane_change_active = False
        self.clear_samples = 0
        self.latest_position = None
        self.last_switch_position = None
        self.waiting_for_adjacent_lane = False

        self.publisher = self.create_publisher(
            Int8, self.get_parameter('target_lane_topic').value, 10)
        self.create_subscription(
            LaneInfo, self.get_parameter('lane_info_topic').value,
            self._on_lane_info, 10)
        self.create_subscription(
            ObstacleInfo, self.get_parameter('obstacle_info_topic').value,
            self._on_obstacle_info, 10)
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value,
            self._on_odometry, 10)
        self.create_subscription(
            Bool, self.get_parameter('lane_change_active_topic').value,
            self._on_lane_change_active, 10)
        self.timer = self.create_timer(
            1.0 / publish_rate, self._publish_target_lane)

    def _validate_parameters(self, publish_rate):
        if (not math.isfinite(self.min_adjacent_confidence)
                or not math.isfinite(self.rearm_distance)
                or not math.isfinite(publish_rate)):
            raise ValueError('mission manager parameters must be finite')
        if not 0.0 <= self.min_adjacent_confidence <= 1.0:
            raise ValueError('min_adjacent_confidence must be in [0.0, 1.0]')
        if self.clear_samples_required < 1:
            raise ValueError('clear_samples_required must be positive')
        if self.rearm_distance <= 0.0:
            raise ValueError('rearm_distance_m must be positive')
        if publish_rate <= 0.0:
            raise ValueError('publish_rate_hz must be positive')

    def _on_lane_info(self, message):
        self.lane_stamp = self._stamp(message)
        self.latest_lane_info = message
        self._try_switch_lane()

    def _on_odometry(self, message):
        self.odom_stamp = self._stamp(message)
        position = message.pose.pose.position
        # During a lane change the car points across the road. Without a gyro the wheels do not know how much,
        # and the way it drives is only about 5 cm longer than the road.
        if self.finish_by_distance or not self.lane_change_active:
            turn = message.pose.pose.orientation
            self.road_yaw = 2 * math.atan2(turn.z, turn.w)
        if self.travelled is None:
            self.travelled = position.x
        else:       # with its sign: each new reading can move the estimate back a little
            self.travelled += ((position.x - self.latest_position[0]) * math.cos(self.road_yaw)
                               + (position.y - self.latest_position[1]) * math.sin(self.road_yaw))
        self.latest_position = (position.x, position.y)
        if self.change_at and self.travelled >= self.change_at[0] and not self.lane_change_active:
            self.change_at.pop(0)
            self.target_lane = 1 - self.target_lane
            self.get_logger().info(f'{self.travelled:.2f} m driven: changing to the {"left" if self.target_lane else "right"} lane')
        self._maybe_rearm()
        progress = self.travelled if self.finish_by_distance else position.x
        if (not self.finished and progress >= self.finish_x
                and self.completed_switches >= self.required_switches
                and not self.lane_change_active and self.target_lane == 0):
            self.finished = True
            self.get_logger().info(f'FINISHED: estimated axle reached {self.finish_x:.2f} m')

    def _on_lane_change_active(self, message):
        if self.lane_change_active and not message.data:
            self.completed_switches += 1
        self.lane_change_active = message.data
        if not self.lane_change_active:
            self._maybe_rearm()

    @staticmethod
    def _stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def _on_obstacle_info(self, message):
        self.range_stamp = self._stamp(message)
        if math.isnan(message.distance):
            return
        self.valid_range_stamp = self.range_stamp
        if not self.use_sensor:
            return
        if message.detected:
            self.obstacle_active = True
            self.clear_samples = 0
            self._try_switch_lane()
            return

        if not self.obstacle_active:
            return
        self.clear_samples = min(
            self.clear_samples + 1, self.clear_samples_required)
        self._maybe_rearm()

    def _try_switch_lane(self):
        if (not self.obstacle_active or self.obstacle_handled
                or self.latest_lane_info is None or self.finished):
            return

        lane = self.latest_lane_info
        next_lane = alternate_lane(
            self.target_lane,
            lane.lane_detected,
            lane.left_adjacent_lane_detected,
            lane.left_adjacent_confidence,
            lane.right_adjacent_lane_detected,
            lane.right_adjacent_confidence,
            self.min_adjacent_confidence,
        )
        if next_lane is None and self.other_lane_known and lane.lane_detected:
            next_lane = 1 - self.target_lane
        if next_lane is None:
            if not self.waiting_for_adjacent_lane:
                self.get_logger().warning(
                    'Obstacle detected, but no confident adjacent lane is available')
                self.waiting_for_adjacent_lane = True
            return

        self.target_lane = next_lane
        self.obstacle_handled = True
        self.last_switch_position = self.latest_position
        self.waiting_for_adjacent_lane = False
        self.get_logger().info(
            f'Switching target to {"left" if next_lane == 1 else "right"} lane')

    def _maybe_rearm(self):
        if not self.obstacle_active:
            return
        if not obstacle_rearm_ready(
                self.clear_samples,
                self.clear_samples_required,
                self.obstacle_handled,
                self.latest_position,
                self.last_switch_position,
                self.rearm_distance,
                self.lane_change_active):
            return

        self.obstacle_active = False
        self.obstacle_handled = False
        self.clear_samples = 0
        self.last_switch_position = None
        self.get_logger().info('Obstacle cleared; ready for the next one')

    def _publish_target_lane(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        # A stamp can be a moment ahead of this program's clock, because they travel separately.
        # One missing distance reading is normal; the car waits only after .3 s without a good one (7.5 cm of road).
        limits = ((self.lane_stamp, .5), (self.valid_range_stamp, .3), (self.odom_stamp, .5))
        fresh = all(t is not None and -.05 <= now-t <= limit for t, limit in limits)
        stop = Bool()
        stop.data = self.finished or not fresh or self.waiting_for_adjacent_lane
        self.stop_pub.publish(stop)
        done = Bool()
        done.data = self.finished
        self.finished_pub.publish(done)
        message = Int8()
        message.data = self.target_lane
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
    node = MissionManagerNode()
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
