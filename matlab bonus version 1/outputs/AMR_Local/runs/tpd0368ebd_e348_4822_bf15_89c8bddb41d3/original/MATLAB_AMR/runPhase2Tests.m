function runPhase2Tests()
%RUNPHASE2TESTS Validate ideal sensors and isolated perception in base MATLAB.
cfg = amrConfig();
cal = cameraCalibration(cfg);
task1 = makeWorld(1, cfg);
task2 = makeWorld(2, cfg);
laneSettings = cfg.perception.lane;
threshold = cfg.perception.obstacleThreshold;
tol = 1e-12;

fprintf('MATLAB AMR Phase 2 tests\nMATLAB %s (%s)\n\n', version, computer);
assert(max(abs(cal.position - [0.16, 0, 0.12])) < tol);
assert(max(abs(cfg.sensors.range.position - [0.185, 0, 0.02])) < tol);
assert(max(abs(cfg.sensors.imu.position - [0.08, 0, 0.03])) < tol);
assert(abs(cal.groundZ + 0.035) < tol);
assert(abs(cal.focal - 320 / tan(0.7)) < tol);
opticalAxis = cameraRays(cal.principal, cal);
assert(max(abs(opticalAxis - [cos(0.5236), 0, -sin(0.5236)])) < tol);
fprintf('PASS  Rear-axle mounts, pinhole intrinsics and downward optical axis\n');

testPoses = [2, 0, 0; 2, 0.075, 0; 2, -0.075, 0; ...
             2, 0, 0.20; 2, 0, -0.20; 2, 0.075, -0.17; 2, -0.075, 0.17];
names = {'centered', 'left offset', 'right offset', 'positive yaw', 'negative yaw', ...
         'left offset + negative yaw', 'right offset + positive yaw'};
fprintf('\nNominal Task 1 camera cases\n');
fprintf('%-30s %12s %12s %10s\n', 'Pose', 'Offset err m', 'Yaw err rad', 'Confidence');
errors = zeros(size(testPoses, 1), 2);
for k = 1:size(testPoses, 1)
    pose = testPoses(k, :);
    frame = renderCamera(pose, task1, cal, cfg);
    assert(isa(frame, 'uint8') && isequal(size(frame), [480, 640]));
    assert(any(frame(:) <= laneSettings.blackThreshold) && any(frame(:) > laneSettings.blackThreshold));
    lanes = detectLanes(frame, cal, laneSettings);
    errors(k, :) = checkLane(lanes.current, pose, 0);
    assert(~lanes.left.available && ~lanes.right.available);
    fprintf('%-30s %12.6f %12.6f %10.3f\n', names{k}, errors(k, 1), errors(k, 2), ...
        lanes.current.confidence);
end
fprintf('PASS  Centered, signed offsets, signed yaw, and combined offsets/yaw\n');

pose = [2, -0.20, 0.08];
frame = renderCamera(pose, task2, cal, cfg);
lanes = detectLanes(frame, cal, laneSettings);
adjacentErrors = [checkLane(lanes.current, pose, -0.20); checkLane(lanes.left, pose, 0.20)];
assert(~lanes.right.available);
pose = [2, 0.20, -0.08];
lanes = detectLanes(renderCamera(pose, task2, cal, cfg), cal, laneSettings);
adjacentErrors = [adjacentErrors; checkLane(lanes.current, pose, 0.20); ...
    checkLane(lanes.right, pose, -0.20)];
assert(~lanes.left.available);
fprintf('PASS  Both Task 2 adjacency directions, including yaw\n');

missing = task1;
missing.tape = zeros(0, 4);
estimate = detectLanes(renderCamera([2, 0, 0], missing, cal, cfg), cal, laneSettings);
assert(~estimate.current.available && ~estimate.left.available && ~estimate.right.available);
assert(estimate.current.confidence == 0 && isnan(estimate.current.lateralOffset) && ...
    isnan(estimate.current.headingError));
missing.tape = task1.tape(1, :);
estimate = detectLanes(renderCamera([2, 0, 0], missing, cal, cfg), cal, laneSettings);
assert(~estimate.current.available && ~estimate.left.available && ~estimate.right.available);
missing = task2;
missing.tape(2, :) = [];
estimate = detectLanes(renderCamera([2, 0, 0], missing, cal, cfg), cal, laneSettings);
assert(~estimate.current.available);
missing = task2;
missing.tape(1, :) = [];
estimate = detectLanes(renderCamera([2, -0.20, 0], missing, cal, cfg), cal, laneSettings);
assert(~estimate.current.available);
fprintf('PASS  Missing tape, single stripe, missing divider and adjacent-only view\n');

% Place a box over a tape stripe. Compare independently rendered masked pixels.
blocking = cfg;
blocking.task(1).obstacleCenters = [2.74, 0.20, 0.10];
pose = [2, 0, 0];
clearFrame = renderCamera(pose, task1, cal, cfg);
blockedFrame = renderCamera(pose, makeWorld(1, blocking), cal, blocking);
occluded = nnz(clearFrame <= laneSettings.blackThreshold & ...
    blockedFrame > laneSettings.blackThreshold);
assert(occluded > 50 && any(blockedFrame(:) == 112) && any(blockedFrame(:) == 128));
fprintf('PASS  Perspective box surfaces occluded %d tape pixels\n', occluded);

% From rear axle x=3.003, the range origin is x=3.188 and the first front
% obstacle face is x=3.9. The 0.01 m sensor resolution rounds the 0.712 m hit.
[measurement, rays] = simulateRange([3.003, -0.20, 0], task2, cfg);
known = 3.9 - (3.003 + 0.185);
rangeError = abs(measurement.distance - known);
assert(numel(rays) == 5 && all(isfinite(rays)) && rays(3) == measurement.distance);
assert(rangeError <= 0.01);
hit = detectObstacle(measurement, threshold);
assert(hit.valid && hit.detected && hit.distance == measurement.distance);
[measurement, rays] = simulateRange([2.8, -0.38, 0], task2, cfg);
offAxisDistance = (3.9 - (2.8 + 0.185)) / cos(0.13);
offAxisError = abs(measurement.distance - offAxisDistance);
assert(nnz(isfinite(rays)) == 1 && isfinite(rays(5)) && offAxisError <= 0.01);
fprintf('PASS  Five rays, axial range %.3f m (error %.4f m), off-axis error %.4f m\n', ...
    hit.distance, rangeError, offAxisError);

far = detectObstacle(simulateRange([0.499, -0.20, 0], task2, cfg), threshold);
assert(far.valid && ~far.detected && abs(far.distance - 3.22) < tol);
noReturn = {simulateRange([2, 0, 0], task1, cfg), ...
    simulateRange([-1, -0.20, 0], task2, cfg), simulateRange([3.705, -0.20, 0], task2, cfg)};
for k = 1:numel(noReturn)
    absent = detectObstacle(noReturn{k}, threshold);
    assert(~absent.valid && ~absent.detected && isinf(absent.distance));
end
for invalid = [NaN, -inf, inf, -0.01, 0.019, 4.01]
    measurement.distance = invalid;
    absent = detectObstacle(measurement, threshold);
    assert(~absent.valid && ~absent.detected && isinf(absent.distance));
end
measurement.distance = 1.5;
assert(detectObstacle(measurement, threshold).detected);
measurement.distance = 1.51;
assert(~detectObstacle(measurement, threshold).detected);
measurement.distance = 0.02;
assert(detectObstacle(measurement, threshold).valid);
measurement.distance = 4;
assert(detectObstacle(measurement, threshold).valid);
fprintf('PASS  Detection threshold, bounded returns, below-minimum, above-maximum and absent\n');

pose = [2, 0, 3.20];
wheelRates = [3, 9];
imu = simulateImu(pose, wheelRates, cfg);
assert(abs(imu.yaw - (3.20 - 2*pi)) < tol && abs(imu.angularVelocity - 1.3125) < tol);
[encoders, next] = simulateEncoders([0.1, -0.2], [4, -7], cfg.sim.dt);
assert(isequal(encoders.angles, [0.1, -0.2]) && isequal(encoders.angularVelocity, [4, -7]));
assert(max(abs(next - [0.14, -0.27])) < tol);
fprintf('PASS  Ideal IMU yaw/rate and signed encoder angles/rates\n');

angles = [0.1, -0.2];
pose = [2, 0, 0];
freshCamera = [];
freshRange = [];
for tick = 0:20
    [sample, angles] = sampleSensors(tick, pose, wheelRates, angles, task1, cal, cfg);
    assert(abs(sample.time - tick * 0.01) < tol);
    assert(~isempty(sample.imu) && ~isempty(sample.encoders));
    assert(abs(sample.imu.yaw - tick * 0.013125) < tol);
    assert(abs(sample.imu.angularVelocity - 1.3125) < tol);
    assert(max(abs(sample.encoders.angles - ([0.1, -0.2] + tick * 0.01 * wheelRates))) < tol);
    if ~isempty(sample.camera)
        freshCamera(end + 1) = tick; %#ok<AGROW>
    end
    if ~isempty(sample.range)
        freshRange(end + 1) = tick; %#ok<AGROW>
    end
    pose = stepDrive(pose, wheelRates, cfg);
end
assert(isequal(freshCamera, 0:5:20) && isequal(freshRange, 0:5:20));
fprintf('PASS  100 Hz IMU/encoders and 20 Hz camera/range over 21 fixed ticks\n');

worst = max([errors; adjacentErrors], [], 1);
fprintf('\nMaximum offset error: %.6f m (limit 0.01 m)\n', worst(1));
fprintf('Maximum heading error: %.6f rad (limit 0.03 rad)\n', worst(2));
fprintf('Maximum range error: %.6f m (limit 0.01 m)\n', max(rangeError, offAxisError));
fprintf('All 9 Phase 2 test groups passed.\n');
end

function error = checkLane(lane, pose, laneY)
assert(lane.available && lane.confidence > 0 && lane.confidence <= 1, ...
    'Required lane unavailable at axle pose [%.3f %.3f %.3f].', pose);
expectedOffset = (pose(2) - laneY) / cos(pose(3));
expectedHeading = -pose(3);
error = abs([lane.lateralOffset - expectedOffset, lane.headingError - expectedHeading]);
assert(error(1) <= 0.01 && error(2) <= 0.03, ...
    'Lane errors at pose [%.3f %.3f %.3f]: %.6f m, %.6f rad.', pose, error);
end
