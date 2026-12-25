"""Where the road runs, and how much the motors pull to one side.

Each camera picture says where the lane was when the picture was taken. The wheels and
the gyro carry that forward to now, so a late picture, or a moment without one while
turning, does not mislead the steering. Only sensor values are used.
"""

from collections import deque
import math
from statistics import median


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


class SlipTurn:
    """How much a slipping tyre turns the car, learned from the camera.

    The road does not turn. If it seems to turn while the car drives, the car turned and its
    wheels did not notice.
    """

    def __init__(self, over_m=0.5, limit_per_m=1.2):
        self.over, self.limit = over_m, limit_per_m
        self.per_metre, self.last = 0.0, None

    def update(self, turned_rad, driven_m):
        """Return the turning, in rad per metre, that cancels the slip."""
        new = 0.0 if self.last is None or not turned_rad else turned_rad - self.last
        self.last = turned_rad
        self.per_metre += (new - self.per_metre * driven_m) / self.over
        self.per_metre = max(-self.limit, min(self.limit, self.per_metre))
        return self.per_metre


class HeadingRate:
    """How fast the heading error changes, from the camera alone: the D of a PD control."""

    def __init__(self, smooth_s=0.1):
        self.smooth, self.rate, self.last = smooth_s, 0.0, None

    def update(self, stamp, heading_rad):
        """Return rad/s. A picture after a gap starts it again."""
        if self.last is None or not 0.0 < stamp - self.last[0] < 0.25:
            self.rate = 0.0
        else:
            dt = stamp - self.last[0]
            new = max(-3.0, min(3.0, (heading_rad - self.last[1]) / dt))     # a real car does not turn faster
            self.rate += (new - self.rate) * dt / (self.smooth + dt)
        self.last = stamp, heading_rad
        return self.rate


def follow_camera(last, stamp, offset, heading, share=0.7):
    """Return (time, offset, heading) of the lane from the pictures alone. A gap starts it again."""
    if last is None or not 0.0 < stamp - last[0] < 0.5:
        return stamp, offset, heading
    return stamp, last[1] + share * (offset - last[1]), last[2] + share * (heading - last[2])


class Ahead:
    """Where the car will be when a new command reaches the wheels.

    A picture is old when it is read, and the wheels answer late. What was ordered since then is known,
    so it is added to what the picture shows. It uses the orders, not the wheel counts, which can be wrong.
    """

    def __init__(self, wheels_late_s):
        self.late, self.orders = wheels_late_s, deque(maxlen=60)      # (time, m/s, rad/s, how long)

    def order(self, now, speed, turn, seconds):
        self.orders.append((now, speed, turn, seconds))

    def predict(self, picture_time, beside, heading):
        """(metres driven since the picture, distance to the lane, angle to the road) at that moment."""
        driven = 0.0
        for sent, speed, turn, seconds in self.orders:
            if sent > picture_time - self.late:
                heading -= turn * seconds
                beside += speed * seconds * math.sin(heading)
                driven += speed * seconds
        return driven, beside, heading


class RoadFrame:
    """The direction of the road and the centre line of the lane the car should be in."""

    def __init__(self, lane_width_m, lookahead_m, gain=0.3, min_confidence=0.5,
                 max_heading_rad=0.3, max_angle_jump_rad=0.12, max_offset_jump_m=0.08,
                 pictures_to_start=6, agree_angle_rad=0.05, agree_offset_m=0.04):
        self.lane_width = lane_width_m
        self.lookahead = lookahead_m
        self.gain = gain
        self.min_confidence = min_confidence
        self.max_heading = max_heading_rad
        self.max_angle_jump = max_angle_jump_rad
        self.max_offset_jump = max_offset_jump_m
        self.agree_angle = agree_angle_rad
        self.agree_offset = agree_offset_m
        self.poses = deque(maxlen=60)
        self.doubts = deque(maxlen=pictures_to_start)    # pictures that do not fit, or came before the start
        self.angle = self.centre = self.seen = None
        self.turned = 0.0       # sum of the corrections: how far the wheels were wrong about the car's direction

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
        if self.angle is not None:
            old = self.centre - self._across(x, y)
            # The camera may be reading the neighbouring lane, exactly one width away.
            step = error + self.lane_width * round((old - error) / self.lane_width) - old
            turn = wrap_angle(angle - self.angle)
            if abs(turn) <= self.max_angle_jump and abs(step) <= self.max_offset_jump:
                self.doubts.clear()
                self.angle = wrap_angle(self.angle + self.gain * turn)
                self.turned += self.gain * turn
                self.centre = old + self.gain * step + self._across(x, y)
                self.seen = stamp
                return True
        self.doubts.append((stamp, x, y, angle, error))
        return self._start_from_doubts()

    def _start_from_doubts(self):
        """Start, or start again, only from several pictures in a row that agree with each other.

        One wrong picture can then neither set the road's direction nor lock out the right ones.
        """
        if len(self.doubts) < self.doubts.maxlen or self.doubts[-1][0] - self.doubts[0][0] > 1.5:
            return False
        first = self.doubts[0][3]
        turns = [wrap_angle(d[3] - first) for d in self.doubts]
        middle = median(turns)
        if max(abs(t - middle) for t in turns) > self.agree_angle:
            return False
        angle = wrap_angle(first + middle)
        across = [e - x * math.sin(angle) + y * math.cos(angle) for _, x, y, _, e in self.doubts]
        centre = median(across)
        if max(abs(a - centre) for a in across) > self.agree_offset:
            return False
        if self.angle is not None:      # keep to the lane it was following
            _, x, y, _, _ = self.doubts[-1]
            here = -x * math.sin(angle) + y * math.cos(angle)
            old = self.centre - self._across(x, y)
            centre += self.lane_width * round((old - (centre - here)) / self.lane_width)
        self.angle, self.centre, self.seen = angle, centre, self.doubts[-1][0]
        self.doubts.clear()
        return True

    def change_lane(self, direction):
        """Aim for the lane one width to the left (+1) or right (-1)."""
        self.centre += direction * self.lane_width

    def errors(self, x, y, yaw):
        """(distance to the lane centre, positive to the left; angle to the road)."""
        return self.centre - self._across(x, y), wrap_angle(self.angle - yaw)

    def along(self, dx, dy):
        return dx * math.cos(self.angle) + dy * math.sin(self.angle)
