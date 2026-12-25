function [target, state, event] = task2Controller(state, time, camera, obstacle, odom, control, mission, avoidance)
%TASK2CONTROLLER Combine the shared lane follower with a local avoidance maneuver.
% Camera, range and odometry are estimates or measurements. Settings contain no map.
if isempty(state)
    state = struct('mode', 'seeking_lane', 'reason', '', 'progress', 0, ...
        'following', [], 'mission', [], 'change', []);
end
target = [0, 0];
event = struct('request', false, 'start', false, 'complete', false, ...
    'rearmed', false, 'blocked', false, 'progress', NaN, ...
    'lateralReference', NaN, 'lateralEstimate', NaN);
if strcmp(state.mode, 'stopped')
    return
end

fault = laneControlFault(time, camera, odom, control);
if isempty(fault) && (isempty(obstacle) || ~obstacle.healthy || obstacle.time > time ...
        || time - obstacle.time > mission.rangeTimeout)
    fault = 'stale_range';
end
if isempty(fault) && obstacle.detected && obstacle.distance <= avoidance.emergencyRange
    fault = 'obstacle_too_close';
end
if ~isempty(fault)
    state.mode = 'stopped';
    state.reason = fault;
    return
end

[state.mission, action] = updateTask2Mission(state.mission, obstacle, camera, ...
    odom, ~isempty(state.change), mission, avoidance);
event.request = action.request;
event.rearmed = action.rearmed;
event.blocked = action.blocked;
if event.blocked
    state.mode = 'blocked';
    return
end

yaw = wrapYaw(odom.pose(3) + (time - odom.time) * odom.angularVelocity);
if strcmp(state.mission.phase, 'pending') && isempty(state.change)
    if ~camera.available
        event.blocked = true;
        state.mode = 'blocked';
        return
    end
    if isempty(state.following)
        direction = wrapYaw(yaw + camera.headingError);
    else
        direction = state.following.laneDirection;
    end
    state.change = struct('origin', odom.pose(1:2), 'yaw', direction, ...
        'forward', [cos(direction), sin(direction)], ...
        'left', [-sin(direction), cos(direction)], 'shift', state.mission.shift);
    event.start = true;
end

if ~isempty(state.change)
    change = state.change;
    delta = odom.pose(1:2) - change.origin;
    progress = dot(delta, change.forward);
    lateral = dot(delta, change.left);
    total = avoidance.approachLength + avoidance.holdLength + avoidance.settleLength;
    [reference, relativeHeading, headingSlope] = avoidanceReference(progress, change.shift, avoidance);
    event.progress = progress;
    event.lateralReference = reference;
    event.lateralEstimate = lateral;
    if progress >= total
        state.change = [];
        event.complete = true;
    else
        state.mode = 'avoiding';
        if ~isempty(state.following)
            state.progress = dot(odom.pose(1:2), state.following.progressDirection);
        end
        headingError = wrapYaw(change.yaw + relativeHeading - yaw);
        fadeLength = avoidance.headingFadeFraction * avoidance.settleLength;
        fade = quinticBlend((progress - (total - fadeLength)) / fadeLength);
        headingGain = avoidance.headingGain + fade * ...
            (avoidance.settleHeadingGain - avoidance.headingGain);
        speed = avoidance.speed;
        turn = speed * (headingSlope + headingGain * headingError ...
            + atan2(avoidance.lateralGain * (reference - lateral), speed));
        limit = avoidance.maxAngularSpeed;
        target = [speed, max(-limit, min(limit, turn))];
        return
    end
end

[target, state.following] = task1Controller(state.following, time, camera, odom, control);
state.mode = state.following.mode;
state.progress = state.following.progress;
state.reason = state.following.reason;
end
