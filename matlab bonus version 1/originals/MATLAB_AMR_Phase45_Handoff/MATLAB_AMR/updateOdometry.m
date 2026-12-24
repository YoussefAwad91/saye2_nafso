function odom = updateOdometry(previous, time, encoders, imu, drive, settings)
%UPDATEODOMETRY Encoder/IMU midpoint odometry in a sensor-initialized local frame.
% The latest encoder and IMU samples carry independent timestamps (s).
if isempty(previous)
    odom = struct('pose', [0, 0, 0], 'time', time, 'initialYaw', NaN, ...
        'forwardSpeed', 0, 'angularVelocity', 0, 'valid', false);
else
    odom = previous;
end

encoderFresh = sampleFresh(encoders, time, settings.sensorTimeout) ...
    && all(isfinite(encoders.angularVelocity));
imuFresh = sampleFresh(imu, time, settings.sensorTimeout);
yawValid = imuFresh && isfinite(imu.yaw);
gyroValid = imuFresh && isfinite(imu.angularVelocity);
odom.valid = encoderFresh && yawValid;
odom.time = time;

if isnan(odom.initialYaw)
    if odom.valid
        odom.initialYaw = imu.yaw;
    end
    return
end

twist = [0, 0];
if encoderFresh
    twist = forwardDrive(encoders.angularVelocity, drive);
end
elapsed = time - previous.time;
yawRate = twist(2);
if gyroValid
    yawRate = imu.angularVelocity;
end

yaw = odom.pose(3);
if yawValid
    nextYaw = wrapYaw(imu.yaw - odom.initialYaw);
else
    nextYaw = wrapYaw(yaw + yawRate * elapsed);
end
midYaw = yaw + 0.5 * wrapYaw(nextYaw - yaw);
odom.pose = [odom.pose(1:2) + elapsed * twist(1) * [cos(midYaw), sin(midYaw)], nextYaw];
odom.forwardSpeed = twist(1);
odom.angularVelocity = yawRate;
end

function fresh = sampleFresh(sample, time, maxAge)
fresh = ~isempty(sample) && sample.time <= time && time - sample.time <= maxAge;
end
