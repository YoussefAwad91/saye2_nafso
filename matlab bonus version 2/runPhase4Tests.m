function results = runPhase4Tests()
%RUNPHASE4TESTS Test mission, trajectory, safety and sensor-driven Task 2.
cfg = amrConfig();
fprintf('MATLAB AMR Phase 4 tests\nMATLAB %s (%s)\n\n', version, computer);
testReference(cfg.avoidance);
testMission(cfg);
testIsolationAndWatchdog(cfg);

results.nominal = legacy.runTask2();
checkTwoSwitchRun(results.nominal, cfg);
printRun('Nominal course', results.nominal);
invalid = results.nominal;
invalid.trace.detected(find(invalid.trace.request, 1)) = false;
invalid.trace.pose(end, 2) = -0.05; % axle in the right lane, part of footprint outside it
invalidMetrics = scoreTask2(invalid, cfg);
assert(invalidMetrics.dividerContactSamplesOutsideChange > 0 && ~invalidMetrics.finishInRightLane);
fprintf('      Evaluator rejects an unauthorized divider contact and a straddling final footprint\n');

shifted = cfg;
shifted.task(2).obstacleCenters(:, 1) = shifted.task(2).obstacleCenters(:, 1) + [0.35; -0.35];
results.shifted = runScenario(shifted);
checkTwoSwitchRun(results.shifted, cfg);
nominalX = results.nominal.trace.pose(results.nominal.trace.request, 1);
shiftedX = results.shifted.trace.pose(results.shifted.trace.request, 1);
assert(shiftedX(1) - nominalX(1) > 0.25 && nominalX(2) - shiftedX(2) > 0.25);
printRun('Relocated obstacles', results.shifted);

clearCourse = cfg;
clearCourse.task(2).obstacleCenters = zeros(0, 3);
results.clear = runScenario(clearCourse);
m = results.clear.metrics;
assert(results.clear.score.finished && strcmp(m.stopReason, 'finished'));
assert(m.finishInRightLane && isinf(m.minObstacleClearance));
assert(m.dividerContactSamplesOutsideChange == 0);
assert(m.switches == 0 && m.dividerCrossings == 0 && ...
    m.collisions == 0 && m.outerViolations == 0 && m.outerTapeContacts == 0);
fprintf('PASS  No-obstacle course finished in %.3f s with zero switches\n', m.completionTime);

blocked = cfg;
blocked.control.timeout = 12;
world = makeWorld(2, blocked);
world.tape(3, 1:2) = [12, 13]; % remove the left outer marking from the visible course
results.blocked = simulateLaneTask(world, blocked);
[results.blocked.metrics, results.blocked.score] = scoreTask2(results.blocked, blocked);
trace = results.blocked.trace;
first = find(trace.blocked, 1);
assert(~isempty(first) && trace.detected(first) && trace.range(first) <= cfg.perception.obstacleThreshold);
assert(all(trace.velocity(first:end, 1) == 0) && ~any(trace.request));
assert(results.blocked.metrics.collisions == 0 && results.blocked.metrics.outerViolations == 0);
assert(strcmp(results.blocked.metrics.stopReason, 'timeout') && ~results.blocked.score.finished);
assert(~results.blocked.metrics.finishInRightLane && ...
    results.blocked.metrics.dividerContactSamplesOutsideChange == 0);
fprintf('PASS  Blocked adjacent lane stopped at t=%.2f s, axle x=%.3f m, range %.2f m\n', ...
    trace.time(first), trace.pose(first, 1), trace.range(first));
fprintf('\nAll 7 Phase 4 test groups passed.\n');
end

function testReference(s)
approach = s.approachLength;
pass = approach + s.holdLength;
total = pass + s.settleLength;
shift = 0.41;
for progress = [0, approach, pass, total]
    [y, angle, dAngle] = avoidanceReference(progress, shift, s);
    [negativeY, negativeAngle, negativeSlope] = avoidanceReference(progress, -shift, s);
    assert(abs(y + negativeY) < 1e-12 && abs(angle + negativeAngle) < 1e-12 ...
        && abs(dAngle + negativeSlope) < 1e-12);
    assert(abs(angle) < 1e-12 && abs(dAngle) < 1e-12);
end
assert(abs(avoidanceReference(0, shift, s)) < 1e-12);
assert(abs(avoidanceReference(approach/2, shift, s) - s.clearanceShift/2) < 1e-12);
assert(abs(avoidanceReference((approach+pass)/2, shift, s) - s.clearanceShift) < 1e-12);
assert(abs(avoidanceReference((pass+total)/2, shift, s) - (s.clearanceShift+shift)/2) < 1e-12);
assert(abs(avoidanceReference(total, shift, s) - shift) < 1e-12);
p = approach/3;
[~, angle, derivative] = avoidanceReference(p, shift, s);
[~, ahead] = avoidanceReference(p + 1e-5, shift, s);
[~, behind] = avoidanceReference(p - 1e-5, shift, s);
assert(angle > 0 && abs(derivative - (ahead - behind)/2e-5) < 1e-8);
fprintf('PASS  Mirrored quintic shifts, hold, smooth joins and analytical heading derivative\n');
end

function testMission(cfg)
mission = cfg.mission;
avoidance = cfg.avoidance;
camera = testCamera(mission.minConfidence - 0.01);
odom = testOdometry(0, 0);
hit = testRange(0, true);
[state, event] = updateTask2Mission([], hit, camera, odom, false, mission, avoidance);
assert(event.blocked && ~event.request && state.targetLane == 0);
camera.left.confidence = mission.minConfidence;
camera.right.confidence = mission.minConfidence;
[state, event] = updateTask2Mission(state, hit, camera, odom, false, mission, avoidance);
assert(event.request && state.targetLane == 1 && strcmp(state.phase, 'pending'));
[~, event] = updateTask2Mission(state, hit, camera, odom, false, mission, avoidance);
assert(~event.request);

clear = testRange(0.05, false);
[state, event] = updateTask2Mission(state, clear, camera, testOdometry(0.05, 3), false, mission, avoidance);
assert(~event.rearmed && state.clearCount == 1);
[state, event] = updateTask2Mission(state, clear, camera, testOdometry(0.10, 3), false, mission, avoidance);
assert(~event.rearmed && state.clearCount == 1); % replayed message
[state, ~] = updateTask2Mission(state, testRange(0.10, true), camera, ...
    testOdometry(0.10, 3), false, mission, avoidance);
assert(state.clearCount == 0);
for time = [0.15, 0.20, 0.25]
    [state, event] = updateTask2Mission(state, testRange(time, false), camera, ...
        testOdometry(time, 3), false, mission, avoidance);
    assert(~event.rearmed && strcmp(state.phase, 'pending'));
end
assert(state.clearCount == 3);
[state, event] = updateTask2Mission(state, testRange(0.30, false), camera, ...
    testOdometry(0.30, 3), true, mission, avoidance);
assert(~event.rearmed && strcmp(state.phase, 'active'));
[state, event] = updateTask2Mission(state, testRange(0.35, false), camera, ...
    testOdometry(0.35, 2.19), false, mission, avoidance);
assert(~event.rearmed && strcmp(state.phase, 'cooldown'));
[state, event] = updateTask2Mission(state, testRange(0.40, false), camera, ...
    testOdometry(0.40, 2.20), false, mission, avoidance);
assert(event.rearmed && strcmp(state.phase, 'armed'));
[state, event] = updateTask2Mission(state, testRange(0.45, true), camera, ...
    testOdometry(0.45, 2.30), false, mission, avoidance);
assert(event.request && state.targetLane == 0);
fprintf('PASS  Adjacent confidence, distinct clear samples, pending/active interlock and 2.2 m rearm\n');
end

function testIsolationAndWatchdog(cfg)
sources = {'task2Controller.m', 'updateTask2Mission.m', 'detectLanes.m', ...
    'detectObstacle.m', 'updateOdometry.m'};
[files, products] = matlab.codetools.requiredFilesAndProducts(sources);
[~, names] = cellfun(@fileparts, files, 'UniformOutput', false);
allowed = {'task2Controller', 'updateTask2Mission', 'avoidanceReference', 'quinticBlend', ...
    'task1Controller', 'laneControlFault', 'wrapYaw', 'detectLanes', 'cameraRays', ...
    'detectObstacle', 'updateOdometry', 'forwardDrive'};
assert(isequal(sort(names(:)), sort(allowed(:))) && isequal({products.Name}, {'MATLAB'}));
camera = testCamera(1);
camera.time = 0.25;
[target, state] = task2Controller([], 0.25, camera, testRange(0, false), ...
    testOdometry(0.25, 0), cfg.control, cfg.mission, cfg.avoidance);
assert(all(target == 0) && strcmp(state.reason, 'stale_range'));
near = testRange(0.25, true);
near.distance = cfg.avoidance.emergencyRange;
[target, state] = task2Controller([], 0.25, camera, near, testOdometry(0.25, 0), ...
    cfg.control, cfg.mission, cfg.avoidance);
assert(all(target == 0) && strcmp(state.reason, 'obstacle_too_close'));
fprintf('PASS  Isolated autonomy dependencies, stale range and near-field stop\n');
end

function result = runScenario(cfg)
result = simulateLaneTask(makeWorld(2, cfg), cfg);
[result.metrics, result.score] = scoreTask2(result, cfg);
end

function checkTwoSwitchRun(result, cfg)
trace = result.trace;
m = result.metrics;
assert(strcmp(m.stopReason, 'finished') && result.score.finished, ...
    'Task stopped at world x %.3f with reason %s.', m.finishX, m.stopReason);
assert(m.switches == 2 && m.completedChanges == 2 && m.dividerCrossings == 2);
assert(m.collisions == 0 && m.outerViolations == 0 && m.outerTapeContacts == 0);
assert(m.minObstacleClearance >= 0.05 && isfinite(m.minObstacleClearance));
assert(m.laneKeepingRMSE < 0.02 && m.positionRMSE < 0.002 && m.maxYawError < 1e-10);
assert(m.dividerTapeContacts == 6 && m.dividerContactSamplesOutsideChange == 0);
assert(m.finishInRightLane && abs(result.score.finishPose(1) - result.world.finishX) < 1e-12);
assert(m.estimatedProgress >= cfg.control.finishDistance && ...
    m.estimatedProgress - cfg.control.finishDistance <= cfg.control.cruiseSpeed / cfg.control.hz + 1e-9);
assert(m.maxAngularSpeed <= cfg.avoidance.maxAngularSpeed + 1e-10 && ...
    m.maxAngularAcceleration <= cfg.control.maxAngularAcceleration + 1e-10);
assert(isequal(trace.targetLane(trace.request)', [1, 0]) && trace.targetLane(end) == 0);
requested = find(trace.request);
completed = find(trace.changeComplete);
rearmed = find(trace.rearmed);
assert(all(trace.detected(requested)) && all(trace.range(requested) <= cfg.perception.obstacleThreshold));
assert(all(completed > requested) && numel(rearmed) == 2 && all(rearmed > completed));
assert(rearmed(1) < requested(2) && any(trace.finishSegment));
end

function printRun(label, result)
trace = result.trace;
m = result.metrics;
fprintf('PASS  %s: actual finish %.3f s, final axle x %.3f m\n', label, m.completionTime, m.finishX);
fprintf('      Maneuver starts at axle x %.3f and %.3f m, ranges %.2f and %.2f m\n', ...
    trace.pose(trace.changeStart, 1), trace.range(trace.changeStart));
fprintf('      %d changes, %d divider crossings, %d divider contacts, %d outer contacts, %d boundary violations, %d collisions\n', ...
    m.completedChanges, m.dividerCrossings, m.dividerTapeContacts, m.outerTapeContacts, ...
    m.outerViolations, m.collisions);
fprintf('      Peak yaw rate %.4f rad/s, peak yaw acceleration %.4f rad/s^2\n', ...
    m.maxAngularSpeed, m.maxAngularAcceleration);
fprintf('      Clearance %.6f m, lane-keeping RMSE %.6f m, localization XY RMSE/max %.6f / %.6f m\n', ...
    m.minObstacleClearance, m.laneKeepingRMSE, m.positionRMSE, m.maxPositionError);
fprintf('      Localization yaw RMSE/max %.3g / %.3g rad, divider samples outside maneuvers %d\n', ...
    m.yawRMSE, m.maxYawError, m.dividerContactSamplesOutsideChange);
fprintf('      Finish footprint y=[%.4f, %.4f] m, stopped y=[%.4f, %.4f] m, local progress %.6f m\n', ...
    m.finishFootprintY, m.stoppedFootprintY, m.estimatedProgress);
end

function sample = testRange(time, detected)
sample = struct('time', time, 'detected', detected, 'distance', inf, 'healthy', true);
if detected
    sample.distance = 1.5;
end
end

function camera = testCamera(confidence)
camera = struct('time', 0, 'available', true, 'lateralOffset', 0, ...
    'headingError', 0, 'farthestX', 1.5);
camera.left = struct('available', true, 'confidence', confidence, ...
    'lateralOffset', -0.4, 'headingError', 0);
camera.right = struct('available', true, 'confidence', confidence, ...
    'lateralOffset', 0.4, 'headingError', 0);
end

function odom = testOdometry(time, x)
odom = struct('time', time, 'pose', [x, 0, 0], 'angularVelocity', 0, 'valid', true);
end
