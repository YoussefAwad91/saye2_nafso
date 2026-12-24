function image = renderCamera(pose, world, cal, cfg)
%RENDERCAMERA Render an 8-bit grayscale frame with ideal pinhole visibility.
% Only this simulator consumes world geometry and the ground-truth pose.
height = cal.imageSize(1);
width = cal.imageSize(2);
[col, row] = meshgrid(1:width, 1:height);
rotation = sensorRotation([0, 0, pose(3)]);
axle = [pose(1:2), -cal.groundZ];
rays = cameraRays([col(:), row(:)], cal) * rotation';
origin = axle + cal.position * rotation';

n = numel(col);
gray = repmat(uint8(235), n, 1); % background clear of the dark tape threshold
visibleDepth = inf(n, 1);
visibleGround = rays(:, 3) < 0;
groundDepth = -origin(3) ./ rays(:, 3);
groundXY = origin(1:2) + groundDepth .* rays(:, 1:2);
floor = visibleGround & inClip(groundDepth, cal.clip) & inRectangle(groundXY, world.floor);
gray(floor) = 213;
visibleDepth(floor) = groundDepth(floor);
gray(floor & inRectangle(groundXY, [world.x, world.y])) = 180;

% Paint the visible top faces of the thin tape boxes at their SDF height.
tapeDepth = (cfg.road.tapeThickness - origin(3)) ./ rays(:, 3);
tapeXY = origin(1:2) + tapeDepth .* rays(:, 1:2);
tapeVisible = visibleGround & inClip(tapeDepth, cal.clip);
for stripe = 1:size(world.tape, 1)
    hit = tapeVisible & tapeDepth < visibleDepth & inRectangle(tapeXY, world.tape(stripe, :));
    gray(hit) = 5;
    visibleDepth(hit) = tapeDepth(hit);
end

boxes = sensorBoxBounds(world, cfg);
for k = 1:size(boxes, 1)
    depth = rayBoxDistance(origin, rays, boxes(k, :));
    hit = inClip(depth, cal.clip) & depth < visibleDepth;
    hitPoints = origin + depth(hit) .* rays(hit, :);
    faces = repmat(uint8(112), nnz(hit), 1);
    faces(abs(hitPoints(:, 1) - boxes(k, 1)) < 1e-9 | ...
          abs(hitPoints(:, 1) - boxes(k, 2)) < 1e-9) = 128;
    faces(abs(hitPoints(:, 3) - boxes(k, 6)) < 1e-9) = 151;
    gray(hit) = faces;
    visibleDepth(hit) = depth(hit);
end
image = reshape(gray, height, width);
end

function inside = inRectangle(xy, box)
inside = xy(:, 1) >= box(1) & xy(:, 1) <= box(2) & ...
         xy(:, 2) >= box(3) & xy(:, 2) <= box(4);
end

function inside = inClip(depth, clip)
inside = depth >= clip(1) & depth <= clip(2);
end
