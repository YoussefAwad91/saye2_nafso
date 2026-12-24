function result = runTask2(recordPlayback)
%RUNTASK2 Run the nominal two-lane avoidance course.
if nargin < 1
    recordPlayback = false;
end
cfg = amrConfig();
world = makeWorld(2, cfg);
result = simulateLaneTask(world, cfg, recordPlayback);
[result.metrics, result.score] = scoreTask2(result, cfg);
if nargout == 0
    disp(result.metrics);
    plotTask2(result);
end
end
