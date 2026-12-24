function result = runTask1(initialLateralOffset, recordPlayback)
%RUNTASK1 Simulate Task 1. The optional offset (m) changes only the plant spawn.
if nargin < 1
    initialLateralOffset = 0;
end
if nargin < 2
    recordPlayback = false;
end
validateattributes(initialLateralOffset, {'numeric'}, {'scalar', 'real', 'finite'});
cfg = amrConfig();
world = makeWorld(1, cfg);
world.spawn(2) = world.spawn(2) + initialLateralOffset;
result = simulateLaneTask(world, cfg, recordPlayback);
[result.metrics, result.score] = scoreTask1(result.trace, world, cfg, result.controller);
if nargout == 0
    disp(result.metrics);
    plotTask1(result);
end
end
