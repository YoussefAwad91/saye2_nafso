function scene = buildLaneScene3D(ax, world, cfg, showMountLabels)
%BUILDLANESCENE3D Draw configured world solids and a movable rear-axle assembly.
hold(ax, 'on');
floorZ = cfg.road.floorCenter(3) + [-1, 1] * cfg.road.floorSize(3) / 2;
floorPatch = solidBox(ax, [world.floor, floorZ], [0.82, 0.84, 0.86], 'Floor');
floorPatch.FaceLighting = 'none';
for k = 1:size(world.tape, 1)
    solidBox(ax, [world.tape(k, :), 0, cfg.road.tapeThickness], [0.035, 0.039, 0.045], 'Tape');
end
boxes = sensorBoxBounds(world, cfg);
for k = 1:size(boxes, 1)
    solidBox(ax, boxes(k, :), [0.62, 0.34, 0.21], 'Obstacle');
end

markHeight = cfg.road.tapeThickness + 0.002;
markCourse(ax, world.x(1), world.y, markHeight, [0.12, 0.32, 0.53], 'START', ~showMountLabels);
markCourse(ax, world.finishX, world.y, markHeight, [0.08, 0.42, 0.32], 'FINISH', ~showMountLabels);

scene.robot = hgtransform('Parent', ax, 'Tag', 'RobotAxleTransform');
robot = cfg.robot;
center = [robot.chassisCenterX, 0, robot.chassisCenterZ];
halfSize = robot.chassisSize / 2;
bounds = reshape([center - halfSize; center + halfSize], 1, []);
solidBox(scene.robot, bounds, [0.16, 0.38, 0.69], 'Chassis');

scene.wheels = gobjects(1, 2);
side = [1, -1];
for k = 1:2
    scene.wheels(k) = hgtransform('Parent', scene.robot, 'Tag', 'WheelSpinTransform');
    drawWheel(scene.wheels(k), robot.wheelRadius, robot.wheelWidth, side(k));
end

[x, y, z] = sphere(16);
r = robot.casterRadius;
surface('Parent', scene.robot, 'XData', robot.casterCenterX + r * x, ...
    'YData', r * y, 'ZData', robot.casterCenterZ + r * z, ...
    'FaceColor', [0.68, 0.73, 0.79], 'EdgeColor', 'none', ...
    'FaceLighting', 'gouraud', 'Tag', 'Caster');

markSensor(scene.robot, cfg.sensors.camera, [0.15, 0.61, 0.83], ...
    robot.wheelRadius, 'Camera', showMountLabels);
markSensor(scene.robot, cfg.sensors.range, [0.85, 0.36, 0.12], ...
    robot.wheelRadius, 'Range', showMountLabels);
scene.miss = line(ax, NaN, NaN, NaN, 'Color', [0.22, 0.47, 0.59], ...
    'LineStyle', ':', 'LineWidth', 1.1, 'Tag', 'RangeMiss');
scene.hit = line(ax, NaN, NaN, NaN, 'Color', [0.97, 0.36, 0.08], ...
    'LineWidth', 1.6, 'Tag', 'RangeHit');
scene.trail = line(ax, NaN, NaN, NaN, 'Color', [0.13, 0.41, 0.68], 'LineWidth', 1.1);
end

function part = solidBox(parent, bounds, color, tag)
x = bounds(1:2);
y = bounds(3:4);
z = bounds(5:6);
vertices = [x(1), y(1), z(1); x(2), y(1), z(1); x(2), y(2), z(1); x(1), y(2), z(1); ...
    x(1), y(1), z(2); x(2), y(1), z(2); x(2), y(2), z(2); x(1), y(2), z(2)];
faces = [1, 4, 3, 2; 5, 6, 7, 8; 1, 2, 6, 5; 2, 3, 7, 6; 3, 4, 8, 7; 4, 1, 5, 8];
part = patch('Parent', parent, 'Vertices', vertices, 'Faces', faces, 'FaceColor', color, ...
    'EdgeColor', 'none', 'FaceLighting', 'flat', 'AmbientStrength', 0.72, 'Tag', tag);
end

function drawWheel(parent, radius, width, outerSign)
n = 32;
angles = (0:n-1)' * (2 * pi / n);
circle = radius * [cos(angles), sin(angles)];
vertices = [circle(:, 1), -width / 2 * ones(n, 1), circle(:, 2); ...
    circle(:, 1), width / 2 * ones(n, 1), circle(:, 2)];
next = [2:n, 1]';
indices = (1:n)';
patch('Parent', parent, 'Vertices', vertices, 'Faces', [indices, indices+n, next+n, next], ...
    'FaceColor', [0.12, 0.14, 0.17], 'EdgeColor', 'none', 'FaceLighting', 'gouraud', 'Tag', 'WheelTread');
patch('Parent', parent, 'Vertices', vertices, 'Faces', [1:n; 2*n:-1:n+1], ...
    'FaceColor', [0.21, 0.23, 0.27], 'EdgeColor', 'none', 'FaceLighting', 'flat', 'Tag', 'WheelFace');
for angle = [0, 2*pi/3, 4*pi/3]
    radial = radius * [0.14, 0.76];
    line('Parent', parent, 'XData', radial * cos(angle), 'ZData', radial * sin(angle), ...
        'YData', outerSign * (width / 2 + 0.0003) * [1, 1], ...
        'Color', [0.64, 0.76, 0.84], 'LineWidth', 1.2);
end
end

function markCourse(ax, x, y, z, color, label, showLabel)
line(ax, [x, x], y, [z, z], 'Color', color, 'LineWidth', 2, 'Tag', label);
if showLabel
    text(ax, x, y(2) + 0.10, z + 0.02, label, 'Color', color, ...
        'HorizontalAlignment', 'center', 'FontSize', 8, 'FontWeight', 'bold');
end
end

function markSensor(parent, sensor, color, length, label, showLabel)
origin = sensor.position;
rotation = sensorRotation(sensor.rpy);
tip = origin + length * rotation(:, 1)';
line('Parent', parent, 'XData', origin(1), 'YData', origin(2), 'ZData', origin(3), ...
    'LineStyle', 'none', 'Marker', 'o', 'MarkerSize', 6, 'MarkerFaceColor', color, ...
    'MarkerEdgeColor', [0.10, 0.17, 0.24], 'Tag', [label, 'Mount']);
line('Parent', parent, 'XData', [origin(1), tip(1)], 'YData', [origin(2), tip(2)], ...
    'ZData', [origin(3), tip(3)], 'Color', color, 'LineWidth', 1.6);
if showLabel
    text('Parent', parent, 'Position', origin + [0, 0, 0.020], 'String', label, ...
        'Color', [0.12, 0.20, 0.30], 'FontSize', 8, 'HorizontalAlignment', 'center', ...
        'Tag', [label, 'MountLabel']);
end
end
