function score = evaluateRun(poses, world, cfg)
%EVALUATERUN Score a ground-truth pose log, one row per fixed step starting at t=0.
% Columns of poses are rear-axle [x y yaw]. The evaluator is read-only.
% Contact and excursions are sampled. An event starts when its flag becomes true.
validateattributes(poses, {'numeric'}, {'real', 'finite', 'nonempty', '2d', 'ncols', 3});
n = size(poses, 1);
score.time = (0:n-1)' * cfg.sim.dt;
score.elapsedTime = score.time(end);
score.contactNames = {'left drive', 'right drive', 'front caster'};
score.collision = false(n, size(world.obstacles, 1));
score.obstacleClearance = zeros(size(score.collision)); % planar footprint gap (m)
score.tapeContact = false(n, 3, size(world.tape, 1));
score.outerViolation = false(n, 2); % right, left
score.dividerCrossing = false(n, 1);
previousSide = 0;
touchedDivider = false;
tol = 1e-12; % m, geometric comparison tolerance

for k = 1:n
    shape = robotGeometry(poses(k, :), cfg);
    for obstacle = 1:size(world.obstacles, 1)
        box = world.obstacles(obstacle, :);
        score.collision(k, obstacle) = footprintHits(shape, box, tol);
        if ~score.collision(k, obstacle)
            score.obstacleClearance(k, obstacle) = footprintGap(shape, box);
        end
    end
    for stripe = 1:size(world.tape, 1)
        tape = world.tape(stripe, :);
        for wheel = 1:2
            tread = shape.tread(:, :, wheel);
            score.tapeContact(k, wheel, stripe) = verticesHit(tread, tape, tol);
        end
        score.tapeContact(k, 3, stripe) = circleHits(shape.casterCenter, 0, tape, tol);
    end

    % Only the finite road segment has lateral boundaries. The ends are open.
    bounds = shape.bounds;
    if bounds(3) < world.y(1) - tol
        score.outerViolation(k, 1) = footprintHits(shape, ...
            [world.x, bounds(3), world.y(1) - tol], 0);
    end
    if bounds(4) > world.y(2) + tol
        score.outerViolation(k, 2) = footprintHits(shape, ...
            [world.x, world.y(2) + tol, bounds(4)], 0);
    end

    % A crossing requires a footprint to enter the finite stripe and clear
    % it on the opposite side. Touching it and retreating is not a crossing.
    if ~isempty(world.divider)
        if bounds(2) < world.x(1) || bounds(1) > world.x(2)
            previousSide = 0;
            touchedDivider = false;
            continue
        end
        side = double(bounds(3) > world.divider(4) + tol) ...
             - double(bounds(4) < world.divider(3) - tol);
        if side == 0
            touchedDivider = touchedDivider || footprintHits(shape, world.divider, tol);
        else
            score.dividerCrossing(k) = previousSide == -side && touchedDivider;
            previousSide = side;
            touchedDivider = false;
        end
    end
end

score.collisionEvents = risingEdges(score.collision);
score.tapeEvents = risingEdges(score.tapeContact);
score.outerEvents = risingEdges(score.outerViolation);
score.collisionCount = nnz(score.collisionEvents);
score.minObstacleClearance = min([inf; score.obstacleClearance(:)]);
score.tapeContactCount = nnz(score.tapeEvents);
score.outerViolationCount = nnz(score.outerEvents);
score.dividerCrossingCount = nnz(score.dividerCrossing);

% Interpolate a forward crossing from the two axle samples that bracket it.
axleX = poses(:, 1);
before = find(axleX(1:end-1) < world.finishX & axleX(2:end) >= world.finishX);
fraction = (world.finishX - axleX(before)) ./ (axleX(before + 1) - axleX(before));
score.finishCrossingTimes = score.time(before) + cfg.sim.dt * fraction;
score.finished = ~isempty(before);
score.finishTime = NaN;
score.finishPose = [NaN, NaN, NaN];
if score.finished
    score.finishTime = score.finishCrossingTimes(1);
    k = before(1);
    step = poses(k+1, :) - poses(k, :);
    step(3) = wrapYaw(step(3));
    score.finishPose = poses(k, :) + fraction(1) * step;
end
end

function events = risingEdges(flags)
events = flags & ~cat(1, false(size(flags(1, :, :))), flags(1:end-1, :, :));
end

function hit = footprintHits(shape, box, tol)
hit = circleHits(shape.casterCenter, shape.casterRadius, box, tol);
for k = 1:size(shape.polygons, 3)
    hit = hit || verticesHit(shape.polygons(:, :, k), box, tol);
end
end

function hit = circleHits(center, radius, box, tol)
nearest = min(max(center, box([1, 3])), box([2, 4]));
hit = norm(center - nearest) <= radius + tol;
end

function hit = verticesHit(vertices, box, tol)
% Separating axes for an oriented rectangle (or tread segment) and an AABB.
edges = diff(vertices(1:min(3, size(vertices, 1)), :), 1, 1);
normals = [-edges(:, 2), edges(:, 1)] ./ vecnorm(edges, 2, 2);
axes = [eye(2); normals];
corners = [box(1), box(3); box(2), box(3); box(2), box(4); box(1), box(4)];
a = vertices * axes';
b = corners * axes';
hit = all(max(a, [], 1) + tol >= min(b, [], 1) & ...
          max(b, [], 1) + tol >= min(a, [], 1));
end

function gap = footprintGap(shape, box)
% Disjoint rectangles attain their closest pair at a corner of either one.
low = box([1, 3]);
high = box([2, 4]);
corners = [low; high(1), low(2); high; low(1), high(2)];
gap = pointBoxGap(shape.casterCenter, low, high) - shape.casterRadius;
for k = 1:size(shape.polygons, 3)
    vertices = shape.polygons(:, :, k);
    edges = vertices([2, 4], :) - vertices(1, :);
    lengths = vecnorm(edges, 2, 2);
    axes = edges ./ lengths;
    localCorners = (corners - vertices(1, :)) * axes';
    gap = min([gap, pointBoxGap(vertices, low, high), ...
        pointBoxGap(localCorners, [0, 0], lengths')]);
end
end

function gap = pointBoxGap(points, low, high)
nearest = min(max(points, low), high);
gap = min(vecnorm(points - nearest, 2, 2));
end
