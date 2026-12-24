function obstacle = detectObstacle(measurement, threshold)
%DETECTOBSTACLE Interpret one reduced range measurement. No world input.
distance = measurement.distance;
valid = isfinite(distance) && distance >= measurement.minRange && ...
    distance <= measurement.maxRange;
obstacle = struct('valid', valid, 'detected', false, 'distance', inf);
if valid
    obstacle.distance = distance;
    obstacle.detected = distance <= threshold;
end
end
