"""Follow the detected lane and track smooth lane-change trajectories."""

import math
import signal

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from interfaces.msg import LaneInfo
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Int8

from control.mission_logic import nearest_lane_estimate
from control.road_frame import Ahead, follow_camera, HeadingRate, RoadFrame, SlipTurn, TurnTrim
from control.trajectory import (
    lane_change_reference,
    lane_change_settled,
    lane_change_heading_gain,
    lane_centering_error,
    lane_follow_angular_speed,
    lane_follow_speed,
    obstacle_avoidance_reference,
    rate_limited_angular_speed,
    slow_for_turn,
)


THERE_M, THERE_RAD = .06, .26     # this near the new lane, the lane change is over. Wider limits let it swing out
PULL_GAIN, MAX_PULL = 2., .3       # rad/m for each metre off the middle and metre driven; rad/m


class LaneControllerNode(Node):
    """Track lanes with continuous differential-drive velocity commands."""

    def __init__(self):
        super().__init__('lane_controller_node')
        self.declare_parameter('lane_info_topic')
        self.declare_parameter('odom_topic')
        self.declare_parameter('target_lane_topic')
        self.declare_parameter('cmd_vel_topic')
        self.declare_parameter('lane_change_active_topic')
        self.declare_parameter('cruise_speed_mps')
        self.declare_parameter('lane_width_m')
        self.declare_parameter('lane_center_offset_factor')
        self.declare_parameter('robot_width_m')
        self.declare_parameter('lane_boundary_margin_m')
        self.declare_parameter('lane_change_length_m')
        self.declare_parameter('lane_change_approach_length_m')
        self.declare_parameter('obstacle_pass_distance_m')
        self.declare_parameter('obstacle_clearance_shift_m')
        self.declare_parameter('lateral_gain')
        self.declare_parameter('heading_gain')
        self.declare_parameter('lane_change_heading_gain')
        self.declare_parameter('lane_change_settle_heading_gain')
        self.declare_parameter('max_angular_speed_rps')
        self.declare_parameter('max_lane_follow_angular_speed_rps')
        self.declare_parameter('max_angular_acceleration_rps2')
        self.declare_parameter('min_lane_speed_ratio')
        self.declare_parameter('min_adjacent_confidence')
        self.declare_parameter('control_rate_hz')
        self.declare_parameter('camera_lookahead_m')

        self.cruise_speed = float(self.get_parameter('cruise_speed_mps').value)
        self.lane_width = float(self.get_parameter('lane_width_m').value)
        self.lane_center_offset_factor = float(
            self.get_parameter('lane_center_offset_factor').value)
        self.lane_center_offset = (
            self.lane_center_offset_factor * self.lane_width)
        self.robot_width = float(self.get_parameter('robot_width_m').value)
        self.lane_boundary_margin = float(
            self.get_parameter('lane_boundary_margin_m').value)
        self.lane_change_length = float(
            self.get_parameter('lane_change_length_m').value)
        self.lane_change_approach_length = float(
            self.get_parameter('lane_change_approach_length_m').value)
        self.obstacle_pass_distance = float(
            self.get_parameter('obstacle_pass_distance_m').value)
        self.obstacle_clearance_shift = float(
            self.get_parameter('obstacle_clearance_shift_m').value)
        self.lateral_gain = float(self.get_parameter('lateral_gain').value)
        self.heading_gain = float(self.get_parameter('heading_gain').value)
        self.lane_change_heading_gain = float(
            self.get_parameter('lane_change_heading_gain').value)
        self.lane_change_settle_heading_gain = float(
            self.get_parameter('lane_change_settle_heading_gain').value)
        self.max_angular_speed = float(
            self.get_parameter('max_angular_speed_rps').value)
        self.max_lane_follow_angular_speed = float(
            self.get_parameter('max_lane_follow_angular_speed_rps').value)
        self.max_angular_acceleration = float(
            self.get_parameter('max_angular_acceleration_rps2').value)
        self.min_lane_speed_ratio = float(
            self.get_parameter('min_lane_speed_ratio').value)
        self.min_adjacent_confidence = float(
            self.get_parameter('min_adjacent_confidence').value)
        control_rate = float(self.get_parameter('control_rate_hz').value)
        self.last_angular_speed = 0.0
        self.max_center_offset = (
            self.lane_width / 2.0
            - self.robot_width / 2.0
            - self.lane_boundary_margin
        )
        self.lookahead = float(self.get_parameter('camera_lookahead_m').value)
        self._validate_parameters(control_rate)
        # picture_gain: share of each new picture that is believed. More sees a wrong heading sooner, but shakes more.
        self.road = RoadFrame(self.lane_width, self.lookahead, gain=self.declare_parameter('picture_gain', 0.3).value)
        # Heading gain times this while the car is beside the middle and its nose points further out.
        self.outward_boost = self.declare_parameter('outward_heading_boost', 1.0).value
        # The D of a PD control: rad/s of steering for each rad/s the camera sees the heading error grow. 0: off
        self.heading_d = self.declare_parameter('heading_d_gain', 0.0).value
        self.heading_rate = HeadingRate()
        # Follow the lane on what the camera sees, nothing else. Wheels that slip report turns that never
        # happened, and they can outvote the camera until the car is out of the lane.
        self.camera_only = self.declare_parameter('steer_from_camera_only', False).value
        self.camera_lane = None         # (time of the picture, offset, heading), lightly smoothed
        self.lane_changed = False       # True from the first lane change on
        over = self.declare_parameter('slip_from_camera_m', 0.0).value      # learn a slipping tyre over this distance. 0: off
        self.slip = SlipTurn(over) if over > 0.0 else None
        # With slipping tyres and no gyro the wheels report turns that did not happen. Then only the camera may correct.
        learn = self.declare_parameter('learn_pull_from_wheels', True).value
        self.trim = TurnTrim() if learn else TurnTrim(limit_per_m=0.0)
        # Or from the camera alone: what it sees the car turn, against what was asked .4 s before. In seconds; 0: off.
        # Up to 2.5 rad/m, because a side that covers 90 % when the settings say 70 % already pulls 1.6 rad/m.
        self.pull_from_camera = self.declare_parameter('learn_pull_from_camera_s', 0.0).value
        # Above 0: build the speed up this gently from a stop. One tyre grips first and swings the nose; slowly, the camera catches it sooner.
        self.start_acceleration = self.declare_parameter('start_acceleration_mps2', 0.0).value
        self.start_speed = None
        if self.pull_from_camera > 0.0:
            self.trim = TurnTrim(self.pull_from_camera, limit_per_m=2.5, delay_steps=round(0.4 * control_rate))
        self.pull = 0.0         # rad per metre, to cancel what the camera keeps seeing
        self.add_on_set_parameters_callback(self._on_calibration)
        self.control_period = 1.0 / control_rate
        # Carry each picture forward over the time that it and the wheels are late. How late the wheels answer, s; 0: off
        late = self.declare_parameter('wheels_late_s', 0.0).value
        self.ahead = Ahead(late) if late > 0.0 else None

        self.mission_stop = True
        self.stop_stamp = None
        self.stopped_at = -math.inf
        self.lane_stamp = None
        self.settled_samples = 0
        self.failed = False
        self.create_subscription(Bool, 'mission_stop', self._on_stop, 10)
        self.lane_info = None
        self.odometry = None
        self.requested_lane = None
        self.applied_lane = None
        self.lane_change = None

        self.publisher = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.lane_change_active_publisher = self.create_publisher(
            Bool, self.get_parameter('lane_change_active_topic').value, 10)
        self.create_subscription(
            LaneInfo, self.get_parameter('lane_info_topic').value,
            self._on_lane_info, 10)
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value,
            self._on_odometry, 10)
        self.create_subscription(
            Int8, self.get_parameter('target_lane_topic').value,
            self._on_target_lane, 10)
        self.timer = self.create_timer(1.0 / control_rate, self._control_step)

    def _validate_parameters(self, control_rate):
        numeric_parameters = (
            self.cruise_speed,
            self.lane_width,
            self.lane_center_offset_factor,
            self.robot_width,
            self.lane_boundary_margin,
            self.lane_change_length,
            self.lane_change_approach_length,
            self.obstacle_pass_distance,
            self.obstacle_clearance_shift,
            self.lateral_gain,
            self.heading_gain,
            self.lane_change_heading_gain,
            self.lane_change_settle_heading_gain,
            self.max_angular_speed,
            self.max_lane_follow_angular_speed,
            self.max_angular_acceleration,
            self.min_lane_speed_ratio,
            self.min_adjacent_confidence,
            self.lookahead,
            control_rate,
        )
        if not all(math.isfinite(value) for value in numeric_parameters):
            raise ValueError('lane controller parameters must be finite')
        if self.cruise_speed <= 0.0:
            raise ValueError('cruise_speed_mps must be positive')
        if self.lane_width <= 0.0 or self.robot_width <= 0.0:
            raise ValueError('lane_width_m and robot_width_m must be positive')
        if self.robot_width >= self.lane_width:
            raise ValueError('robot_width_m must be smaller than lane_width_m')
        if self.lane_boundary_margin < 0.0:
            raise ValueError('lane_boundary_margin_m must not be negative')
        if self.max_center_offset <= 0.0:
            raise ValueError('lane geometry leaves no safe center offset')
        if abs(self.lane_center_offset) > self.max_center_offset:
            raise ValueError(
                'lane_center_offset_factor must keep the target inside '
                'the safe lane center limits')
        if self.lane_change_length <= 0.0:
            raise ValueError('lane_change_length_m must be positive')
        if not (0.0 < self.lane_change_approach_length
                < self.obstacle_pass_distance < self.lane_change_length):
            raise ValueError(
                'lane-change approach, pass, and total distances must increase')
        if (self.obstacle_clearance_shift <= 0.0
                or self.obstacle_clearance_shift > self.lane_width):
            raise ValueError(
                'obstacle_clearance_shift_m must be in (0.0, lane_width_m]')
        if (self.lateral_gain <= 0.0 or self.heading_gain <= 0.0
                or self.lane_change_heading_gain <= 0.0
                or self.lane_change_settle_heading_gain <= 0.0):
            raise ValueError('controller gains must be positive')
        if (self.max_angular_speed <= 0.0
                or self.max_lane_follow_angular_speed <= 0.0
                or self.max_angular_acceleration <= 0.0):
            raise ValueError('angular speed and acceleration limits must be positive')
        if self.max_lane_follow_angular_speed > self.max_angular_speed:
            raise ValueError(
                'max_lane_follow_angular_speed_rps must not exceed '
                'max_angular_speed_rps')
        if not 0.0 <= self.min_adjacent_confidence <= 1.0:
            raise ValueError('min_adjacent_confidence must be in [0.0, 1.0]')
        if not 0.0 < self.min_lane_speed_ratio <= 1.0:
            raise ValueError('min_lane_speed_ratio must be in (0.0, 1.0]')
        if control_rate <= 0.0:
            raise ValueError('control_rate_hz must be positive')

    def _on_calibration(self, parameters):
        """The camera was calibrated again: forget the road seen with the old tilt."""
        for parameter in parameters:
            if parameter.name == 'camera_lookahead_m':
                self.lookahead = parameter.value
                self.road = RoadFrame(self.lane_width, self.lookahead, gain=self.road.gain)
        return SetParametersResult(successful=True)

    def _on_stop(self, message):
        now = self.get_clock().now().nanoseconds * 1e-9
        if message.data and not self.mission_stop:
            self.stopped_at = now
        elif self.mission_stop and not message.data and self.camera_only and now - self.stopped_at > 1.0:
            # A new drive, maybe from another place: forget a lane change that was not finished.
            self.lane_change, self.camera_lane, self.lane_changed = None, None, False
            self.applied_lane = self.requested_lane
        self.mission_stop = message.data
        self.stop_stamp = now

    def _on_lane_info(self, message):
        self.lane_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.lane_info = message
        if message.lane_detected:
            if self.road.add_picture(self.lane_stamp, message.lateral_offset,
                                     message.heading_error, message.confidence):
                if not self.camera_only:
                    self.heading_rate.update(self.lane_stamp, message.heading_error)
            if self.camera_only:
                self.heading_rate.update(self.lane_stamp, message.heading_error)
                offset = message.lateral_offset
                if self.lane_changed and self.camera_lane:
                    # The detector may still name the old lane. All lanes are one width apart, so count from the last picture.
                    # Compare the car's own place: the one ahead moves half a lane when a picture is missed in a turn.
                    last = self.camera_lane[1] - self.lookahead * math.sin(self.camera_lane[2])
                    offset += self.lane_width * round((last + self.lookahead * math.sin(message.heading_error) - offset) / self.lane_width)
                self.camera_lane = follow_camera(self.camera_lane, self.lane_stamp, offset, message.heading_error)
        self._try_start_lane_change()

    def _on_odometry(self, message):
        self.odometry = message
        self.road.add_pose(
            message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            *self._pose())
        self._try_start_lane_change()

    def _on_target_lane(self, message):
        if message.data not in (0, 1):
            self.get_logger().error(
                f'Ignoring invalid target lane value: {message.data}')
            return
        if self.requested_lane is None:
            self.requested_lane = message.data
            self.applied_lane = message.data
            return
        self.requested_lane = message.data
        self._try_start_lane_change()

    def _try_start_lane_change(self):
        if (self.camera_only and not self.mission_stop and self.camera_lane and self.lane_change is None
                and self.requested_lane != self.applied_lane):
            self._start_camera_lane_change()
            return
        if (self.requested_lane is None or self.requested_lane == self.applied_lane
                or self.lane_change is not None or self.lane_info is None
                or self.odometry is None or self.road.angle is None):
            return

        if self.requested_lane == 1:
            lane_detected = self.lane_info.left_adjacent_lane_detected
            lane_offset = self.lane_info.left_adjacent_lateral_offset
            confidence = self.lane_info.left_adjacent_confidence
        else:
            lane_detected = self.lane_info.right_adjacent_lane_detected
            lane_offset = self.lane_info.right_adjacent_lateral_offset
            confidence = self.lane_info.right_adjacent_confidence

        if (not self.lane_info.lane_detected or not lane_detected
                or not self.min_adjacent_confidence <= confidence <= 1.0
                or not math.isfinite(lane_offset) or not math.isfinite(confidence)
                or (self.requested_lane == 1 and lane_offset <= 0.0)
                or (self.requested_lane == 0 and lane_offset >= 0.0)):
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = self.odometry.header.stamp
        if (self.lane_stamp is None or not -.05 <= now - self.lane_stamp <= .5
                or not -.05 <= now - (stamp.sec + stamp.nanosec * 1e-9) <= .3):
            return
        x, y, yaw = self._pose()
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return
        # A straight path beside the road, even when the car is a little crooked now.
        direction = 1 if self.requested_lane == 1 else -1
        max_shift = self.lane_width + self.max_center_offset
        lateral_shift = max(
            -max_shift,
            min(max_shift, self.road.errors(x, y, yaw)[0]
                + direction * self.lane_width + self.lane_center_offset),
        )
        # One millimetre rejects a degenerate path, not an obstacle-clearance rule.
        if abs(lateral_shift) < .001 or lateral_shift * lane_offset <= 0.0:
            return
        self.road.change_lane(direction)
        self.lane_change = {
            'start_x': x,
            'start_y': y,
            'lateral_shift': lateral_shift,
            # The destination can be closer after drift; do not wait for more drift.
            'clearance_shift': min(self.obstacle_clearance_shift, abs(lateral_shift)),
        }
        self.applied_lane = self.requested_lane
        self._publish_lane_change_active(True)
        self.get_logger().info(
            f'Starting smooth lane change to '
            f'{"left" if self.applied_lane == 1 else "right"}')

    def _start_camera_lane_change(self):
        """Aim for the next lane. From now on the pictures are read as distances to that lane."""
        if self.requested_lane == 0 and not self.lane_changed:
            return      # a wall is beside the right lane: right only after going left in this drive
        stamp, offset, heading = self.camera_lane
        if self.get_clock().now().nanoseconds * 1e-9 - stamp > .3:
            return
        offset += self.lane_width if self.requested_lane == 1 else -self.lane_width
        self.camera_lane, self.lane_changed = (stamp, offset, heading), True
        self.lane_change = {'shift': offset * math.cos(heading) - self.lookahead * math.sin(heading), 'driven': 0.0}
        self.applied_lane = self.requested_lane
        self._publish_lane_change_active(True)
        self.get_logger().info(f'Changing to the {"left" if self.applied_lane == 1 else "right"} lane by the camera')

    def _bend_lane(self, beside, heading, driven_since):
        """During a lane change: (distance, angle) to a line that slides over to the new lane, and its curve.

        The camera says where the car is and where it points. The wheels only say how far along the line
        it is, so a wheel that counts wrong makes the change a little longer or shorter, not crooked.
        """
        change, length = self.lane_change, self.lane_change_length
        speed = max(0.0, self.odometry.twist.twist.linear.x)
        change['driven'] += speed * self.control_period
        if change['driven'] > 0.4 * length and abs(beside) < THERE_M and abs(heading) < THERE_RAD:
            change['driven'] = length       # the camera says it is there. The wheels can count far too little
            change['shift'] = 0.0
        place = change['driven'] + driven_since
        moved, angle = lane_change_reference(place / length, change['shift'], length)
        curve = (lane_change_reference((place + 0.01) / length, change['shift'], length)[1] - angle) / 0.01
        if change['driven'] >= length:
            self.lane_change = None
            self.get_logger().info('Lane change complete')
            self._publish_lane_change_active(False)
        return beside - (change['shift'] - moved), self._wrap_angle(heading + angle), curve

    def _control_step(self):
        command = Twist()
        now = self.get_clock().now().nanoseconds * 1e-9
        odom_stamp = None if self.odometry is None else (self.odometry.header.stamp.sec + self.odometry.header.stamp.nanosec * 1e-9)
        if (self.mission_stop or self.failed or self.stop_stamp is None
                or not -.05 <= now - self.stop_stamp <= .5
                or odom_stamp is None or not -.05 <= now - odom_stamp <= .3
                or self.lane_stamp is None or not -.05 <= now - self.lane_stamp <= .5):
            self.publisher.publish(command)
            self.last_angular_speed = 0.0
            self.start_speed = None
            return

        if self.lane_change is not None and not self.camera_only:
            angular_speed = self._track_lane_change()
            if self.failed:
                self.publisher.publish(command)
                return
            if angular_speed is not None:
                command.linear.x = self._speed_feedback(self.change_speed)
                command.angular.z = self._limit_angular_speed(
                    angular_speed, self.change_speed)
                self.publisher.publish(command)
                return

        if self.lane_info is None:
            self.publisher.publish(command)
            self.last_angular_speed = 0.0
            return

        lane_estimate = nearest_lane_estimate(
            self.lane_info,
            self.min_adjacent_confidence,
        )
        seen = self.camera_only and self.camera_lane and now - self.camera_lane[0] <= .5
        if seen:            # a moment without a lane: go on with the last picture
            lane_estimate = self.camera_lane[1:]
        if lane_estimate is None:
            self.publisher.publish(command)
            self.last_angular_speed = 0.0
            return

        lane_offset, heading_error = lane_estimate
        curve = 0.0         # rad per metre
        if seen and (self.lane_change or self.ahead):
            beside, driven = lane_offset * math.cos(heading_error) - self.lookahead * math.sin(heading_error), 0.0
            if self.ahead:
                driven, beside, heading_error = self.ahead.predict(self.camera_lane[0], beside, heading_error)
            if self.lane_change:
                # The odometry is about as old as the wheels are late, so what is ordered since then counts too.
                beside, heading_error, curve = self._bend_lane(beside, heading_error, driven)
            lane_offset = beside + self.lookahead * math.sin(heading_error)
        if not seen and self.road.angle is not None and now - self.road.seen <= 1.:
            # The same reading, carried forward from when the picture was taken.
            error, heading_error = self.road.errors(*self._pose())
            lane_offset = error + self.lookahead * math.sin(heading_error)
        lane_offset = lane_centering_error(
            lane_offset,
            self.lane_width,
            self.lane_center_offset_factor,
        )
        lane_speed = lane_follow_speed(
            self.cruise_speed,
            lane_offset,
            self.max_center_offset,
            self.min_lane_speed_ratio,
        )
        if self.start_acceleration > 0.0:
            begin = max(0.0, self.odometry.twist.twist.linear.x) if self.start_speed is None else self.start_speed
            self.start_speed = min(self.cruise_speed, begin + self.start_acceleration * self.control_period)
            lane_speed = min(lane_speed, self.start_speed)
        heading_gain = self.heading_gain
        beside = lane_offset - self.lookahead * math.sin(heading_error)
        if beside * heading_error > 0.0:
            heading_gain *= 1.0 + (self.outward_boost - 1.0) * min(1.0, abs(beside) / 0.03)
        angular_speed = lane_follow_angular_speed(
            lane_speed,
            lane_offset,
            heading_error,
            self.lateral_gain,
            heading_gain,
            self.max_lane_follow_angular_speed,
        )
        # Slipping tyres turn the car without the wheels knowing. The camera sees it as an offset
        # that stays, so steer a little more for as long as it is there.
        driven = max(0., self.odometry.twist.twist.linear.x) * self.control_period
        if self.slip:
            self.pull = self.slip.update(self.road.turned, driven)
        else:
            self.pull = max(-MAX_PULL, min(MAX_PULL, self.pull + PULL_GAIN * lane_offset * driven))
        angular_speed += (self.pull + curve) * lane_speed
        if self.heading_rate.last and now - self.heading_rate.last[0] < 0.2:
            angular_speed += self.heading_d * (self.heading_rate.rate + curve * lane_speed)
        command.linear.x = self._speed_feedback(lane_speed)
        command.angular.z = self._limit_angular_speed(angular_speed, lane_speed)
        if self.ahead:
            turning = command.angular.z + self.trim.per_metre * lane_speed      # without what only cancels the pull
            self.ahead.order(now, max(0.0, self.odometry.twist.twist.linear.x), turning, self.control_period)
        self.publisher.publish(command)

    def _speed_feedback(self, reference):
        measured = self.odometry.twist.twist.linear.x
        if not math.isfinite(measured):
            return 0.
        return max(0., min(self.cruise_speed * 1.2, reference + .4 * (reference - measured)))

    def _track_lane_change(self):
        x, y, yaw = self._pose()
        change = self.lane_change
        progress = self.road.along(x - change['start_x'], y - change['start_y'])
        # Distances are to the new lane's centre, which the camera keeps correcting.
        to_centre, to_road = self.road.errors(x, y, yaw)
        to_centre += self.lane_center_offset
        self.change_speed = self.cruise_speed
        desired_lateral, desired_heading = obstacle_avoidance_reference(
            progress,
            change['lateral_shift'],
            change['clearance_shift'],
            self.lane_change_approach_length,
            self.obstacle_pass_distance,
            self.lane_change_length,
        )
        lateral_error = to_centre - (change['lateral_shift'] - desired_lateral)
        heading_error = self._wrap_angle(to_road + desired_heading)
        settled = (lane_change_settled(progress, self.lane_change_length)
                   and abs(lateral_error) <= .025 and abs(heading_error) <= .06)
        self.settled_samples = self.settled_samples + 1 if settled else 0
        late = progress - self.lane_change_length
        if late > .2:
            # Not straight yet: go slower and keep straightening while the lane is known.
            self.change_speed = self.cruise_speed * .6
        now = self.get_clock().now().nanoseconds * 1e-9
        inside = abs(to_centre) <= self.max_center_offset and abs(to_road) <= .15
        lane_known = now - self.road.seen <= 1.
        if late > .8 and not (inside and lane_known):
            self.failed = True
            self.get_logger().error('Lane change failed to settle; latched stop')
            return None
        if self.settled_samples >= 5 or late > .8:
            self.lane_change = None
            # NOTE: last_angular_speed is intentionally NOT reset here.
            self.get_logger().info(
                f'Lane change complete: lat_err={lateral_error:.3f} '
                f'head_err={heading_error:.3f} '
                f'w={self.last_angular_speed:.3f}')
            self._publish_lane_change_active(False)
            self._try_start_lane_change()
            return None

        heading_gain = lane_change_heading_gain(
            progress,
            self.obstacle_pass_distance,
            self.lane_change_length,
            self.lane_change_heading_gain,
            self.lane_change_settle_heading_gain,
        )
        reference_curvature = self._reference_curvature(
            progress, change['lateral_shift'], change['clearance_shift'])
        angular_speed = self.change_speed * (
            reference_curvature
            + heading_gain * heading_error
            + math.atan2(
                self.lateral_gain * lateral_error,
                self.change_speed,
            )
        )
        self.change_speed, angular_speed = slow_for_turn(
            self.change_speed, angular_speed, self.max_angular_speed)
        return angular_speed

    def _reference_curvature(self, progress, lateral_shift, clearance_shift):
        """Numerically differentiate the reference heading along the path."""
        ds = 0.01  # metres
        args = (
            lateral_shift,
            clearance_shift,
            self.lane_change_approach_length,
            self.obstacle_pass_distance,
            self.lane_change_length,
        )
        _, heading_next = obstacle_avoidance_reference(progress + ds, *args)
        _, heading_prev = obstacle_avoidance_reference(progress - ds, *args)
        return (heading_next - heading_prev) / (2.0 * ds)

    def _publish_lane_change_active(self, active):
        message = Bool()
        message.data = active
        self.lane_change_active_publisher.publish(message)

    def _limit_angular_speed(self, angular_speed, speed):
        # Learn only while driving: after a stop the last command was zero.
        moving = self.odometry.twist.twist
        measured = moving.angular.z
        if self.pull_from_camera > 0.0:     # the road seems to turn the other way. NaN, which is skipped, without a new picture
            last = self.heading_rate.last
            now = self.get_clock().now().nanoseconds * 1e-9
            # Not while it gets going: a crawling start would teach it a pull that is not there.
            fresh = last and now - last[0] < 0.3 and moving.linear.x > 0.6 * self.cruise_speed
            measured = -self.heading_rate.rate if fresh else math.nan
        if self.last_angular_speed:
            self.trim.learn(self.last_angular_speed, measured,
                            moving.linear.x, self.control_period)
        else:
            self.trim.restart()
        # The limit is for how fast the car turns. Cancelling the pull comes on top,
        # or a car that pulls right could hardly turn left.
        wanted_turn = max(-self.max_angular_speed,
                          min(self.max_angular_speed, angular_speed))
        self.last_angular_speed = rate_limited_angular_speed(
            self.trim.correct(wanted_turn, speed),
            self.last_angular_speed,
            self.max_angular_speed + self.trim.limit * self.cruise_speed,
            self.max_angular_acceleration,
            self.control_period,
        )
        return self.last_angular_speed

    def _pose(self):
        pose = self.odometry.pose.pose
        return pose.position.x, pose.position.y, self._yaw_from_quaternion(pose.orientation)

    @staticmethod
    def _yaw_from_quaternion(orientation):
        return math.atan2(
            2.0 * (orientation.w * orientation.z
                   + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
        )

    @staticmethod
    def _wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    # Ctrl+C only sets a flag, so the message being handled is finished before closing.
    # A second Ctrl+C stops the program at once, in case it is stuck.
    closing = []

    def close(*_):
        closing.append(True)
        signal.signal(signal.SIGINT, signal.SIG_DFL)

    signal.signal(signal.SIGINT, close)
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LaneControllerNode()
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
