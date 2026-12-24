function imu = simulateImu(pose, wheelRates, cfg)
%SIMULATEIMU Ideal mounted yaw (rad) and z angular velocity (rad/s).
twist = forwardDrive(wheelRates, cfg);
mount = cfg.sensors.imu.rpy;
yaw = pose(3) + mount(3);
imu.yaw = atan2(sin(yaw), cos(yaw));
imu.angularVelocity = twist(2) * cos(mount(1)) * cos(mount(2));
end
