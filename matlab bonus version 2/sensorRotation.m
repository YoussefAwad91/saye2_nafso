function rotation = sensorRotation(rpy)
%SENSORROTATION Sensor-to-parent rotation for ROS roll, pitch, yaw (rad).
r = rpy(1);
p = rpy(2);
y = rpy(3);
roll = [1, 0, 0; 0, cos(r), -sin(r); 0, sin(r), cos(r)];
pitch = [cos(p), 0, sin(p); 0, 1, 0; -sin(p), 0, cos(p)];
yaw = [cos(y), -sin(y), 0; sin(y), cos(y), 0; 0, 0, 1];
rotation = yaw * pitch * roll;
end
