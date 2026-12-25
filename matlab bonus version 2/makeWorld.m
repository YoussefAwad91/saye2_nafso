function world = makeWorld(task, cfg)
%MAKEWORLD Build a task's geometry. Rectangle rows are [xmin xmax ymin ymax].
if nargin < 2
    cfg = amrConfig();
end
validateattributes(task, {'numeric'}, {'scalar', 'integer', '>=', 1, '<=', 2});
spec = cfg.task(task);
world.task = task;
world.spawn = spec.spawn;
world.x = cfg.road.x;
world.y = spec.tapeY([1, end]);
world.laneCenters = (spec.tapeY(1:end-1) + spec.tapeY(2:end)) / 2;
world.finishX = cfg.road.finishX;
world.tape = [repmat(world.x, numel(spec.tapeY), 1), ...
    spec.tapeY(:) + [-1, 1] * (cfg.road.tapeWidth / 2)];
world.divider = world.tape(2:end-1, :);
world.obstacles = rectangleRows(spec.obstacleCenters, cfg.road.obstacleSize);
world.obstacleCenters = spec.obstacleCenters;
world.floor = rectangleRows(cfg.road.floorCenter, cfg.road.floorSize);
end

function boxes = rectangleRows(centers, sizeXYZ)
boxes = [centers(:, 1) + [-1, 1] * sizeXYZ(1) / 2, ...
         centers(:, 2) + [-1, 1] * sizeXYZ(2) / 2];
end
