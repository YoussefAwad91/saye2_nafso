function distance = rayBoxDistance(origin, rays, box)
%RAYBOXDISTANCE First forward hit on an axis-aligned box, Inf for a miss.
% Box is [xmin xmax ymin ymax zmin zmax]. The result is the parameter along
% each ray and is metric distance when that direction has unit length.
entry = -inf(size(rays, 1), 1);
exit = inf(size(entry));
for axisIndex = 1:3
    lo = box(2 * axisIndex - 1) - origin(axisIndex);
    hi = box(2 * axisIndex) - origin(axisIndex);
    component = rays(:, axisIndex);
    parallel = abs(component) < 1e-12;
    if any(parallel) && (lo > 0 || hi < 0)
        entry(parallel) = inf;
        exit(parallel) = -inf;
    end
    crosses = ~parallel;
    a = lo ./ component(crosses);
    b = hi ./ component(crosses);
    entry(crosses) = max(entry(crosses), min(a, b));
    exit(crosses) = min(exit(crosses), max(a, b));
end
distance = entry;
inside = entry < 0;
distance(inside) = exit(inside);
distance(entry > exit | exit < 0) = inf;
end
