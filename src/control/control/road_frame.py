"""Where the road runs, and how much the motors pull to one side.

Each camera picture says where the lane was when the picture was taken. The wheels and
the gyro carry that forward to now, so a late picture, or a moment without one while
turning, does not mislead the steering. Only sensor values are used.
"""

from collections import deque
import math


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TurnTrim:
    """Learn how much the car turns by itself, for example with unequal motors.

    It compares the turning measured by the car's own sensors with the command sent a
    moment earlier, because the wheels answer late. Without that wait, the start of every
    quick turn would look like a pull. The pull grows with speed, so it is kept as turning
    per metre.
    """

    def __init__(self, time_constant_s=3.0, limit_per_m=1.2, delay_steps=4):
        self.time_constant = time_constant_s
        self.limit = limit_per_m
        self.per_metre = 0.0
        # Twice the delay, so a car that has just started again is not learned from.
        self.sent = deque(maxlen=2 * delay_steps + 1)
        self.delay_steps = delay_steps

    def restart(self):
        """Forget the commands from before a stop, but keep what was learned."""
        self.sent.clear()

    def learn(self, sent_rps, measured_rps, speed_mps, dt):
        """Skip a standing or starting car: its wheels do not show the pull."""
        self.sent.append(sent_rps)
        if (len(self.sent) < self.sent.maxlen or speed_mps < 0.1
                or not math.isfinite(measured_rps) or not math.isfinite(speed_mps)):
            return
        pull = (measured_rps - self.sent[-1 - self.delay_steps]) / speed_mps
        self.per_metre += (pull - self.per_metre) * dt / self.time_constant
        self.per_metre = max(-self.limit, min(self.limit, self.per_metre))

    def correct(self, wanted_rps, speed_mps):
        return wanted_rps - self.per_metre * speed_mps


class RoadFrame:
    """The direction of the road and the centre line of the lane the car should be in."""

    def __init__(self, lane_width_m, lookahead_m, gain=0.3, min_confidence=0.5,
                 max_heading_rad=0.3, max_angle_jump_rad=0.12, max_offset_jump_m=0.08):
        self.lane_width = lane_width_m
        self.lookahead = lookahead_m
        self.gain = gain
        self.min_confidence = min_confidence
        self.max_heading = max_heading_rad
        self.max_angle_jump = max_angle_jump_rad
        self.max_offset_jump = max_offset_jump_m
        self.poses = deque(maxlen=60)
        self.angle = self.centre = self.seen = None

    def add_pose(self, stamp, x, y, yaw):
        self.poses.append((stamp, x, y, yaw))

    def _pose_at(self, stamp):
        pose = min(self.poses, key=lambda p: abs(p[0] - stamp), default=None)
        return pose if pose and abs(pose[0] - stamp) <= 0.1 else None

    def _across(self, x, y):
        return -x * math.sin(self.angle) + y * math.cos(self.angle)

    def add_picture(self, stamp, offset, heading, confidence):
        """Correct the estimate with one lane reading. Returns True when it was used."""
        pose = self._pose_at(stamp)
        if (pose is None or confidence < self.min_confidence
                or not math.isfinite(offset) or not math.isfinite(heading)
                or abs(heading) > self.max_heading):
            return False
        _, x, y, yaw = pose
        angle = wrap_angle(yaw + heading)
        # The camera measures ahead of the axle; bring the reading back to the axle.
        error = offset - self.lookahead * math.sin(heading)
        if self.angle is None or stamp - self.seen > 1.5:
            if self.angle is not None:   # after a gap, keep to the nearest lane centre
                old = self.centre - self._across(x, y)
                if abs(wrap_angle(angle - self.angle)) > 2 * self.max_angle_jump:
                    return False
                error += self.lane_width * round((old - error) / self.lane_width)
            self.angle = angle
            self.centre = error + self._across(x, y)
            self.seen = stamp
            return True
        old = self.centre - self._across(x, y)
        # The camera may be reading the neighbouring lane, exactly one width away.
        error += self.lane_width * round((old - error) / self.lane_width)
        turn = wrap_angle(angle - self.angle)
        if abs(turn) > self.max_angle_jump or abs(error - old) > self.max_offset_jump:
            return False
        self.angle = wrap_angle(self.angle + self.gain * turn)
        self.centre = old + self.gain * (error - old) + self._across(x, y)
        self.seen = stamp
        return True

    def change_lane(self, direction):
        """Aim for the lane one width to the left (+1) or right (-1)."""
        self.centre += direction * self.lane_width

    def errors(self, x, y, yaw):
        """(distance to the lane centre, positive to the left; angle to the road)."""
        return self.centre - self._across(x, y), wrap_angle(self.angle - yaw)

    def along(self, dx, dy):
        return dx * math.cos(self.angle) + dy * math.sin(self.angle)
