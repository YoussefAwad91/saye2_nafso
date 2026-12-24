function [metrics, score] = scoreTask2(result, cfg)
%SCORETASK2 Evaluate Task 2 geometry, lane keeping, and localization offline.
trace = result.trace;
world = result.world;
score = evaluateRun(trace.pose, world, cfg);
outerStripes = [1, size(world.tape, 1)];

authorized = authorizedChanges(trace, cfg.perception.obstacleThreshold);
score.dividerContactOutsideChange = any(score.tapeContact(:, :, 2), 2) & ~authorized;

settledLane = repmat(cfg.mission.startLane, size(trace.targetLane));
for k = find(trace.changeComplete)'
    settledLane(k:end) = trace.targetLane(k);
end
laneRows = ~trace.changeActive;
centerY = reshape(world.laneCenters(settledLane(laneRows) + 1), [], 1);
lateralError = trace.pose(laneRows, 2) - centerY;
[positionError, yawError] = localizationErrors(trace);

crossingY = [NaN, NaN];
stopped = robotGeometry(trace.pose(end, :), cfg);
stoppedY = stopped.bounds(3:4);
if score.finished
    crossing = robotGeometry(score.finishPose, cfg);
    crossingY = crossing.bounds(3:4);
end
% Use the inside edges of the right outer stripe and center-divider tape.
rightLaneY = [world.tape(1, 4), world.divider(3)];
finishInRightLane = score.finished && min(crossingY(1), stoppedY(1)) >= rightLaneY(1) ...
    && max(crossingY(2), stoppedY(2)) <= rightLaneY(2);

metrics = struct('completionTime', score.finishTime, 'elapsedTime', score.elapsedTime, ...
    'finishX', trace.pose(end, 1), 'estimatedProgress', trace.progress(end), ...
    'stopReason', result.controller.reason, ...
    'switches', nnz(trace.request), 'completedChanges', nnz(trace.changeComplete), ...
    'dividerCrossings', score.dividerCrossingCount, ...
    'dividerTapeContacts', nnz(score.tapeEvents(:, :, 2)), ...
    'dividerContactSamplesOutsideChange', nnz(score.dividerContactOutsideChange), ...
    'outerTapeContacts', nnz(score.tapeEvents(:, :, outerStripes)), ...
    'outerViolations', score.outerViolationCount, 'collisions', score.collisionCount, ...
    'minObstacleClearance', score.minObstacleClearance, ...
    'laneKeepingRMSE', sqrt(mean(lateralError.^2)), ...
    'positionRMSE', sqrt(mean(positionError.^2)), 'maxPositionError', max(positionError), ...
    'yawRMSE', sqrt(mean(yawError.^2)), 'maxYawError', max(abs(yawError)), ...
    'finishInRightLane', finishInRightLane, 'finishFootprintY', crossingY, ...
    'stoppedFootprintY', stoppedY, ...
    'maxAngularSpeed', max(abs(trace.velocity(:, 2))), ...
    'maxAngularAcceleration', max(abs(diff([0; trace.velocity(:, 2)]))) / cfg.sim.dt);
end

function authorized = authorizedChanges(trace, threshold)
% Only active samples of a maneuver backed by a fresh obstacle-driven request.
authorized = false(size(trace.changeActive));
requests = find(trace.request);
last = 0;
for first = find(trace.changeStart)'
    if first <= last || ~trace.changeActive(first)
        continue
    end
    eligible = requests(requests > last & requests <= first);
    after = find(~trace.changeActive(first:end), 1);
    if isempty(after)
        last = numel(authorized);
    else
        last = first + after - 2;
    end
    if isscalar(eligible) && trace.detected(eligible) && ...
            isfinite(trace.range(eligible)) && trace.range(eligible) <= threshold && ...
            trace.targetLane(eligible) == trace.targetLane(first)
        authorized(first:last) = true;
    end
end
end
