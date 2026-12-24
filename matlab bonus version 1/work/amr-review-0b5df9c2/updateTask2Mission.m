function [state, events] = updateTask2Mission(state, obstacle, camera, odom, changeActive, mission, avoidance)
%UPDATETASK2MISSION Request one lane change per armed obstacle encounter.
% Lane IDs are right=0 and left=1. Inputs are stamped detections and local odometry.
if isempty(state)
    state = struct('phase', 'armed', 'targetLane', mission.startLane, ...
        'lastRangeTime', -inf, 'clearCount', 0, 'switchPosition', [], ...
        'shift', NaN);
end
events = struct('request', false, 'rearmed', false, 'blocked', false);
if obstacle.time > state.lastRangeTime
    state.lastRangeTime = obstacle.time;
    if obstacle.detected
        state.clearCount = 0;
    else
        state.clearCount = min(mission.clearSamples, state.clearCount + 1);
    end
end

if strcmp(state.phase, 'pending') && changeActive
    state.phase = 'active';
elseif strcmp(state.phase, 'active') && ~changeActive
    state.phase = 'cooldown';
end
if strcmp(state.phase, 'cooldown') && state.clearCount >= mission.clearSamples && ...
        norm(odom.pose(1:2) - state.switchPosition) >= mission.rearmDistance
    state.phase = 'armed';
    state.clearCount = 0;
    state.switchPosition = [];
    events.rearmed = true;
end

if strcmp(state.phase, 'armed') && obstacle.detected
    direction = 1 - 2 * state.targetLane;
    if direction > 0
        adjacent = camera.left;
    else
        adjacent = camera.right;
    end
    % Camera lateral offset is axle x=0 cross-section error with the opposite sign.
    shift = -adjacent.lateralOffset * cos(adjacent.headingError);
    safeAdjacent = camera.available && adjacent.available ...
        && adjacent.confidence >= mission.minConfidence ...
        && isfinite(shift) && direction * shift >= avoidance.clearanceShift;
    if safeAdjacent
        state.targetLane = 1 - state.targetLane;
        state.switchPosition = odom.pose(1:2);
        state.shift = direction * min(abs(shift), avoidance.maxShift);
        state.phase = 'pending';
        events.request = true;
    else
        events.blocked = true;
    end
elseif strcmp(state.phase, 'cooldown') && obstacle.detected
    events.blocked = true;
end
end
