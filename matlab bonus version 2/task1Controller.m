function [target, state] = task1Controller(state, time, camera, odom, settings)
%TASK1CONTROLLER One 20 Hz control update using camera features and local odometry.
% Camera fields are time, available, lateralOffset, headingError and farthestX.
% Target is axle forward speed (m/s) and yaw rate (rad/s) before command slew.
if isempty(state)
    state = struct('mode', 'seeking_lane', 'reason', '', ...
        'laneDirection', NaN, 'progressDirection', [NaN, NaN], 'progress', 0, ...
        'lastLaneTime', -inf, 'lastOffset', NaN, 'lastVisibleX', NaN, ...
        'blindStartTime', NaN);
end
target = [0, 0];
if strcmp(state.mode, 'stopped')
    return
end
fault = laneControlFault(time, camera, odom, settings);
if ~isempty(fault)
    state = stopWith(state, fault);
    return
end
% Align the latest 50 Hz heading estimate with the camera and control times.
yaw = wrapYaw(odom.pose(3) + (time - odom.time) * odom.angularVelocity);
hasLane = camera.available && all(isfinite([camera.lateralOffset, camera.headingError, camera.farthestX]));
if ~strcmp(state.mode, 'finish_segment') && hasLane && camera.time > state.lastLaneTime
    frameYaw = wrapYaw(odom.pose(3) + (camera.time - odom.time) * odom.angularVelocity);
    measuredDirection = wrapYaw(frameYaw + camera.headingError);
    if isnan(state.laneDirection)
        state.laneDirection = measuredDirection;
        state.progressDirection = [cos(measuredDirection), sin(measuredDirection)];
    else
        weight = 1 - exp(-(camera.time - state.lastLaneTime) / settings.headingFilterTime);
        state.laneDirection = wrapYaw(state.laneDirection + ...
            weight * wrapYaw(measuredDirection - state.laneDirection));
    end
    state.lastLaneTime = camera.time;
    state.lastOffset = camera.lateralOffset;
    state.lastVisibleX = camera.farthestX;
    state.mode = 'tracking';
end
if isnan(state.laneDirection)
    state = stopWith(state, 'lane_lost');
    return
end

state.progress = dot(odom.pose(1:2), state.progressDirection);
headingError = wrapYaw(state.laneDirection - yaw);
remaining = settings.finishDistance - state.progress;
if strcmp(state.mode, 'finish_segment') && time - state.blindStartTime >= settings.blindTimeLimit
    state = stopWith(state, 'finish_budget');
elseif remaining <= 0
    state = stopWith(state, 'finished');
elseif ~hasLane && strcmp(state.mode, 'tracking')
    % A fresh frame with shortened preceding lane support can mark the end.
    projectedOffset = abs(state.lastOffset) + remaining * abs(tan(headingError));
    likelyEnd = remaining <= settings.finishWindow && ...
        time - state.lastLaneTime <= settings.cameraTimeout && ...
        state.lastVisibleX <= settings.finishViewLimit && ...
        abs(headingError) <= settings.finishHeadingLimit && ...
        projectedOffset <= settings.maxCenterOffset;
    if likelyEnd
        state.mode = 'finish_segment';
        state.blindStartTime = time;
    else
        state = stopWith(state, 'lane_lost');
    end
end

if strcmp(state.mode, 'tracking')
    offset = state.lastOffset;
    relativeOffset = min(abs(offset) / settings.maxCenterOffset, 1);
    speed = settings.cruiseSpeed * (1 - (1 - settings.minSpeedRatio) * relativeOffset^2);
    steering = speed * (settings.headingGain * headingError ...
        + atan2(-settings.lateralGain * offset, speed));
elseif strcmp(state.mode, 'finish_segment')
    speed = settings.cruiseSpeed * settings.minSpeedRatio;
    steering = speed * settings.headingGain * headingError;
else
    return
end
limit = settings.maxAngularSpeed;
target = [speed, max(-limit, min(limit, steering))];
end

function state = stopWith(state, reason)
state.mode = 'stopped';
state.reason = reason;
end
