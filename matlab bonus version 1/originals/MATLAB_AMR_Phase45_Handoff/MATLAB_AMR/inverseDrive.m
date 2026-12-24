function wheelRates = inverseDrive(twist, cfg)
%INVERSEDRIVE Rear-axle [forward m/s, yaw rad/s] -> [left right] (rad/s).
v = twist(1);
yawRate = twist(2);
wheelRates = (v + [-1, 1] * cfg.robot.track / 2 * yawRate) / cfg.robot.wheelRadius;
end
