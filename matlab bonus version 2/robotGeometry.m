function geometry = robotGeometry(pose, cfg)
%ROBOTGEOMETRY Top-down chassis and wheels at rear-axle pose [x y yaw].
% Polygon order: chassis, left drive wheel, right drive wheel.
% Ground contact: transverse drive tread segments and the front caster point.
robot = cfg.robot;
rotation = [cos(pose(3)), sin(pose(3)); -sin(pose(3)), cos(pose(3))];
origin = pose(1:2);
halfTrack = robot.track / 2;
halfTread = robot.wheelWidth / 2;
side = [halfTrack, -halfTrack];
body = rectangle(robot.chassisCenterX, 0, robot.chassisSize(1:2) / 2);
geometry.polygons = zeros(4, 2, 3);
geometry.polygons(:, :, 1) = body * rotation + origin;
geometry.tread = zeros(2, 2, 2);
for k = 1:2
    wheel = rectangle(0, side(k), [robot.wheelRadius, halfTread]);
    geometry.polygons(:, :, k + 1) = wheel * rotation + origin;
    contact = [0, side(k) - halfTread; 0, side(k) + halfTread];
    geometry.tread(:, :, k) = contact * rotation + origin;
end
if isfield(robot,'bracket')
    bracket=robot.bracket;
    geometry.polygons(:,:,4)=rectangle(bracket.position(1),bracket.position(2),reshape(bracket.size(1:2),1,2)/2)*rotation+origin;
end
geometry.casterCenter = [robot.casterCenterX, 0] * rotation + origin;
geometry.casterRadius = robot.casterRadius;

vertices = reshape(permute(geometry.polygons, [1, 3, 2]), [], 2);
low = min(min(vertices, [], 1), geometry.casterCenter - geometry.casterRadius);
high = max(max(vertices, [], 1), geometry.casterCenter + geometry.casterRadius);
geometry.bounds = [low(1), high(1), low(2), high(2)];
end

function vertices = rectangle(x, y, halfSize)
vertices = [-1, -1; 1, -1; 1, 1; -1, 1] .* halfSize + [x, y];
end
