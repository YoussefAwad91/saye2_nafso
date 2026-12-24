function [measurement, rayReturns, rayView] = simulateRange(pose, world, cfg)
%SIMULATERANGE Five calibrated rays, reduced to the nearest valid return.
% The optional per-ray returns and the measurement use metres; Inf is absent.
% The third output contains original world ray segments for offline playback.
sensor = cfg.sensors.range;
worldRotation = sensorRotation([0, 0, pose(3)]);
origin = [pose(1:2), cfg.robot.axleHeight] + sensor.position * worldRotation';
angles = linspace(-sensor.fov / 2, sensor.fov / 2, sensor.rayCount)';
rays = [cos(angles), sin(angles), zeros(size(angles))] * ...
    sensorRotation(sensor.rpy)' * worldRotation';

boxes = sensorBoxBounds(world, cfg);
rayReturns = inf(sensor.rayCount, 1);
for k = 1:size(boxes, 1)
    rayReturns = min(rayReturns, rayBoxDistance(origin, rays, boxes(k, :)));
end

valid = isfinite(rayReturns) & rayReturns >= sensor.limits(1) & rayReturns <= sensor.limits(2);
if nargout > 2
    lengths = repmat(sensor.limits(2), sensor.rayCount, 1);
    lengths(valid) = rayReturns(valid);
    rayView = struct('origin', origin, 'endpoints', origin + lengths .* rays, 'hits', valid);
end
rayReturns(~valid) = inf;
rayReturns(valid) = round(rayReturns(valid) / sensor.resolution) * sensor.resolution;
rayReturns(valid) = max(sensor.limits(1), min(sensor.limits(2), rayReturns(valid)));
measurement = struct('distance', min(rayReturns), ...
    'minRange', sensor.limits(1), 'maxRange', sensor.limits(2));
end
