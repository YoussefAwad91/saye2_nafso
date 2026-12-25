function results = runPhase3Tests()
%RUNPHASE3TESTS Execute Phase 3 odometry, autonomy and interface checks.
cfg = amrConfig();
assert(abs(cfg.control.finishDistance - 9.85) < 1e-12);
fprintf('MATLAB AMR Phase 3 tests\nMATLAB %s (%s)\n\n', version, computer);

testCurvedOdometry(cfg);

results.centered = legacy.runTask1();
checkRun(results.centered, cfg);
printRun('Centered', results.centered);
fprintf('PASS  Nominal centered Task 1\n\n');

results.offset = legacy.runTask1(0.05);
checkRun(results.offset, cfg);
assert(abs(results.offset.trace.pose(1, 2) - 0.05) < 1e-12);
assert(isequal(results.offset.trace.estimate(1, :), [0, 0, 0]));
assert(results.offset.metrics.lateralRMSE < 0.02 && ...
    results.offset.metrics.maxLateralError <= 0.051);
printRun('Unknown +0.05 m offset', results.offset);
fprintf('PASS  Task 1 with undisclosed initial lateral offset\n\n');

testFinishAndWatchdogs(results, cfg.control);
testIsolation(cfg.control);
fprintf('\nAll 5 Phase 3 test groups passed.\n');
end

function testCurvedOdometry(cfg)
drive.robot = cfg.robot;
wheelRates = [4, 10];
speed = 0.245;
yawRate = 1.3125;
times = (0:300)' / 50;
theta = yawRate * times;
expected = [speed / yawRate * sin(theta), speed / yawRate * (1-cos(theta)), wrapYaw(theta)];
estimates = zeros(numel(times), 3, 2);
% Two unrelated global starts give the same sensor-relative odometry.
origins = [3, -1, 2.9; -4, 5, -1.8];
for j = 1:size(origins, 1)
    odom = [];
    origin = origins(j, :);
    rotation = [cos(origin(3)), sin(origin(3)); -sin(origin(3)), cos(origin(3))];
    for k = 1:numel(times)
        t = times(k);
        pose = [expected(k, 1:2) * rotation + origin(1:2), origin(3) + theta(k)];
        encoder = simulateEncoders(t * wheelRates, wheelRates, cfg.sim.dt);
        imu = simulateImu(pose, wheelRates, cfg);
        encoder.time = t;
        imu.time = t;
        odom = updateOdometry(odom, t, encoder, imu, drive, cfg.localization);
        assert(odom.valid);
        estimates(k, :, j) = odom.pose;
    end
end
positionError = vecnorm(estimates(:, 1:2, :) - expected(:, 1:2), 2, 2);
yawError = abs(wrapYaw(estimates(:, 3, :) - expected(:, 3)));
assert(all(estimates(1, :, :) == 0, 'all'));
assert(max(abs(estimates(:, :, 1) - estimates(:, :, 2)), [], 'all') < 1e-12);
assert(max(positionError, [], 'all') < 2e-5 && max(yawError, [], 'all') < 1e-12);

% Odometry remains computable after stale data, but cannot authorize driving.
stale = updateOdometry(odom, times(end) + 0.2, encoder, imu, drive, cfg.localization);
assert(~stale.valid && stale.forwardSpeed == 0);
assert(max(abs(stale.pose - odom.pose)) < 1e-12);
fprintf('PASS  Curved local odometry with IMU wraparound and two global starts\n');
fprintf('      Maximum position error %.9f m, yaw error %.3g rad\n\n', ...
    max(positionError, [], 'all'), max(yawError, [], 'all'));
end

function checkRun(result, cfg)
m = result.metrics;
trace = result.trace;
assert(strcmp(m.stopReason, 'finished') && result.score.finished);
assert(isfinite(m.completionTime) && m.elapsedTime < cfg.control.timeout);
assert(m.estimatedProgress >= cfg.control.finishDistance && ...
    m.estimatedProgress - cfg.control.finishDistance <= cfg.control.cruiseSpeed / cfg.control.hz + 1e-9);
assert(m.collisionCount == 0 && m.tapeContactCount == 0 && m.outerViolationCount == 0);
assert(m.maxAngularSpeed <= cfg.control.maxAngularSpeed + 1e-10);
assert(m.maxAngularAcceleration <= cfg.control.maxAngularAcceleration + 1e-10);
assert(all(trace.velocity(end, :) == 0, 'all') && ...
    all(trace.velocity(:, 1) >= -1e-12 & trace.velocity(:, 1) <= cfg.control.cruiseSpeed + 1e-12));
assert(m.positionRMSE < 0.002 && m.maxYawError < 1e-10);
assert(m.headingRMSE < 0.06 && m.maxHeadingError < 0.15);
assert(abs(trace.pose(end, 2)) < 0.005 && abs(trace.pose(end, 3)) < 0.01);
assert(all(diff(find(trace.odometryUpdate)) == 2));
assert(all(diff(find(trace.controlUpdate)) == 5));
end

function printRun(label, result)
m = result.metrics;
fprintf('%s\n', label);
fprintf('  Actual finish %.4f s | Stop %.3f s | Stop axle x %.4f m | Estimated progress %.4f m\n', ...
    m.completionTime, m.elapsedTime, m.finishX, m.estimatedProgress);
fprintf('  Lateral RMSE/max %.6f / %.6f m | Heading RMSE/max %.6f / %.6f rad\n', ...
    m.lateralRMSE, m.maxLateralError, m.headingRMSE, m.maxHeadingError);
fprintf('  Localization position RMSE/max %.6f / %.6f m | Yaw RMSE/max %.3g / %.3g rad\n', ...
    m.positionRMSE, m.maxPositionError, m.yawRMSE, m.maxYawError);
fprintf('  Max yaw rate %.6f / 0.15 rad/s | Max yaw acceleration %.6f / 0.8 rad/s^2\n', ...
    m.maxAngularSpeed, m.maxAngularAcceleration);
fprintf('  Collisions %d | Tape contacts %d | Boundary violations %d | IMU finish segment %.2f s\n', ...
    m.collisionCount, m.tapeContactCount, m.outerViolationCount, m.finishSegmentTime);
end

function testFinishAndWatchdogs(results, settings)
for run = {results.centered, results.offset}
    result = run{1};
    trace = result.trace;
    first = find(trace.finishSegment, 1);
    assert(~isempty(first) && isnan(trace.cameraOffset(first)));
    assert(trace.progress(first) >= settings.finishDistance - settings.finishWindow);
    assert(result.metrics.finishSegmentTime > 0 && result.metrics.finishSegmentTime < settings.blindTimeLimit);
    assert(~any(isfinite(trace.cameraOffset(trace.finishSegment))));
end

camera = struct('available', true, 'time', 0, 'lateralOffset', 0, ...
    'headingError', 0, 'farthestX', 1.5);
odom = odomInput(0, [0, 0, 0]);
[~, tracking] = task1Controller([], 0, camera, odom, settings);
lost = camera;
lost.time = 0.05;
lost.available = false;
[target, state] = task1Controller(tracking, 0.05, lost, odomInput(0.05, [1, 0, 0]), settings);
assert(all(target == 0) && strcmp(state.reason, 'lane_lost'));
[target, state] = task1Controller(tracking, 0.05, lost, odomInput(0.05, [9.45, 0, 0]), settings);
assert(all(target == 0) && strcmp(state.reason, 'lane_lost')); % no prior shortened view

camera.time = 0.05;
camera.farthestX = 0.48;
[~, tracking] = task1Controller(tracking, 0.05, camera, odomInput(0.05, [9.44, 0, 0]), settings);
lost.time = 0.10;
[target, blind] = task1Controller(tracking, 0.10, lost, odomInput(0.10, [9.45, 0, 0]), settings);
assert(target(1) > 0 && strcmp(blind.mode, 'finish_segment'));
budgetTime = blind.blindStartTime + settings.blindTimeLimit + 0.05;
freshLoss = lost;
freshLoss.time = budgetTime;
[target, state] = task1Controller(blind, budgetTime, freshLoss, ...
    odomInput(budgetTime, [9.45, 0, 0]), settings);
assert(all(target == 0) && strcmp(state.reason, 'finish_budget'));
[target, state] = task1Controller(blind, 0.30, lost, odomInput(0.30, [9.50, 0, 0]), settings);
assert(all(target == 0) && strcmp(state.reason, 'stale_camera'));
odom = odomInput(0.1, [9.45, 0, 0]);
odom.valid = false;
[target, state] = task1Controller(blind, 0.10, lost, odom, settings);
assert(all(target == 0) && strcmp(state.reason, 'stale_motion'));
[target, state] = task1Controller(tracking, 0.15, camera, odomInput(0.05, [9.44, 0, 0]), settings);
assert(all(target == 0) && strcmp(state.reason, 'stale_motion'));
[target, state] = task1Controller(tracking, settings.timeout, camera, odom, settings);
assert(all(target == 0) && strcmp(state.reason, 'timeout'));
fprintf('PASS  Natural end-of-track lane loss, bounded IMU finish, and safe-stop watchdogs\n');
end

function testIsolation(settings)
entry = {'detectLanes.m', 'detectObstacle.m', 'updateOdometry.m', 'task1Controller.m'};
[files, products] = matlab.codetools.requiredFilesAndProducts(entry);
[~, names] = cellfun(@fileparts, files, 'UniformOutput', false);
allowed = {'detectLanes', 'detectObstacle', 'updateOdometry', 'task1Controller', ...
    'cameraRays', 'forwardDrive', 'wrapYaw', 'laneControlFault'};
assert(isequal(sort(names(:)), sort(allowed(:))), 'Unexpected autonomy module dependency.');
assert(isequal({products.Name}, {'MATLAB'}));

camera = struct('available', true, 'time', 0, 'lateralOffset', 0, ...
    'headingError', 0, 'farthestX', 1.5);
[target, state] = task1Controller([], 0, camera, odomInput(0, [0, 0, 0]), settings);
assert(target(1) == settings.cruiseSpeed && target(2) == 0);
% The unchanged camera frame cannot supply the new heading correction.
[target, state] = task1Controller(state, 0.05, camera, odomInput(0.04, [0, 0, 0.04]), settings);
assert(abs(target(2) - (-settings.cruiseSpeed * settings.headingGain * 0.04)) < 1e-12 && state.laneDirection == 0);
camera.time = 0.10;
camera.headingError = 0.16;
[~, state] = task1Controller(state, 0.10, camera, odomInput(0.10, [0, 0, 0.04]), settings);
assert(state.laneDirection > 0 && state.laneDirection < 0.20);
fprintf('PASS  Isolated perception/odometry/control dependencies and IMU-only heading update\n');
end

function odom = odomInput(time, pose)
odom = struct('time', time, 'pose', pose, 'angularVelocity', 0, 'valid', true);
end
