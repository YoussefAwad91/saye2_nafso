# Convention follows REP-103: left is positive, counter-clockwise is positive.
std_msgs/Header header
bool lane_detected
float32 lateral_offset      # m. Positive: lane centre is to the LEFT of the robot
float32 heading_error       # rad. Positive: lane direction is rotated LEFT of robot heading
float32 confidence          # 0.0 to 1.0
