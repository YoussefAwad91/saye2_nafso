function runPhase1Tests()
%RUNPHASE1TESTS Execute Phase 1 checks in base MATLAB.
cfg = amrConfig();
task1 = makeWorld(1, cfg);
task2 = makeWorld(2, cfg);
tol = 1e-11;

fprintf('MATLAB AMR Phase 1 tests\nMATLAB %s (%s)\n\n', version, computer);
assert(cfg.sim.dt == 0.01 && isequal(task1.x, [0, 10]) && isequal(task2.x, task1.x));
assert(isequal(task1.y, [-0.20, 0.20]) && isequal(task2.y, [-0.40, 0.40]));
assertClose(diff(task1.tape(:, 3:4), 1, 2), [0.02; 0.02], tol);
assertClose(diff(task2.tape(:, 3:4), 1, 2), [0.02; 0.02; 0.02], tol);
assertClose(task2.laneCenters, [-0.20, 0.20], tol);
assert(isempty(task1.obstacles));
assertClose(task2.obstacleCenters, [4, -0.20, 0.10; 8, 0.20, 0.10], tol);
assertClose(task2.obstacles, [3.9, 4.1, -0.3, -0.1; 7.9, 8.1, 0.1, 0.3], tol);
assertClose(task1.spawn, [0.15, 0, 0], tol);
assertClose(task2.spawn, [0.15, -0.20, 0], tol);
fprintf('PASS  World dimensions, tape, spawns and obstacle layout\n');

shape = robotGeometry([0, 0, 0], cfg);
width = diff(shape.bounds(3:4));
assert(width <= cfg.robot.maxWidth);
assertClose(width, 0.18, tol);
assertClose(shape.bounds, [-0.035, 0.18, -0.09, 0.09], tol);
assertClose(shape.casterCenter, [0.16, 0], tol);
assertClose(mean(shape.polygons(:, :, 1), 1), [0.08, 0], tol);
assertClose(reshape(mean(shape.tread, 1), 2, 2), [0, 0; 0.08, -0.08], tol);
fprintf('PASS  Rear-axle geometry and %.3f m overall width\n', width);

initial = [0.27, -0.15, 0.6];
t = (0:400)' * cfg.sim.dt;
straight = poseLog(initial, [8, 8], numel(t) - 1, cfg);
expected = initial + t * [0.28 * cos(initial(3)), 0.28 * sin(initial(3)), 0];
err = assertClose(straight, expected, tol);
fprintf('PASS  Straight line trajectory, maximum error %.3g m\n', err);

turn = poseLog(initial, [3, 9], numel(t) - 1, cfg);
v = 0.21;
omega = 1.3125;
heading = initial(3) + omega * t;
expectedXY = initial(1:2) + (v / omega) * ...
    [sin(heading) - sin(initial(3)), cos(initial(3)) - cos(heading)];
xyErr = assertClose(turn(:, 1:2), expectedXY, tol);
yawErr = assertClose(turn(:, 3), heading, tol);
spin = poseLog(initial, [4, -4], numel(t) - 1, cfg);
assertClose(spin, initial + t * [0, 0, -1.75], tol);
fprintf('PASS  Circular trajectory, maximum errors %.3g m and %.3g rad; in-place turn\n', ...
    xyErr, yawErr);

roundTrip = 0;
for wheels = [3, 9; -6, -2; 10, -8; 0, 0]'
    twist = forwardDrive(wheels', cfg);
    roundTrip = max(roundTrip, assertClose(inverseDrive(twist, cfg), wheels', tol));
end
for twist = [0.3, -0.6; -0.25, 1.2; 0, -1.8]'
    assertClose(forwardDrive(inverseDrive(twist', cfg), cfg), twist', tol);
end
fprintf('PASS  Forward and inverse kinematics, maximum wheel-rate error %.3g rad/s\n', roundTrip);

% Axle outside the first obstacle while the chassis nose hits it.
collision = evaluateRun([3.6, -0.2, 0; 3.8, -0.2, 0; 3.8, -0.2, 0], task2, cfg);
assert(isequal(collision.collision, logical([0, 0; 1, 0; 1, 0])));
assert(collision.collisionCount == 1 && collision.collisionEvents(2, 1));
% Here only the right wheel intersects. Verify the second obstacle separately.
assert(evaluateRun([4, -0.025, 0], task2, cfg).collision(1));
assert(isequal(evaluateRun([7.85, 0.20, 0.3], task2, cfg).collision, [false, true]));
assertClose(collision.obstacleClearance(:, 1), [0.12; 0; 0], tol);
assert(collision.minObstacleClearance == 0);
gaps = evaluateRun([3.70, 0, 0; 3.70, -0.20, pi/2], task2, cfg);
assertClose(gaps.obstacleClearance(:, 1), [hypot(0.02, 0.04); 0.11], tol);
assertClose(gaps.minObstacleClearance, hypot(0.02, 0.04), tol);
assert(isinf(evaluateRun([0, 0, 0], task1, cfg).minObstacleClearance));
fprintf('PASS  Footprint collisions and analytical obstacle clearances, including rotated wheels\n');

% Left wheel center y=0.185 m is clear, but its tread reaches 0.195 m.
tape = evaluateRun([2, 0, 0; 2, 0.105, 0; 2, 0.105, 0; 2, 0, 0], task1, cfg);
assert(isequal(find(tape.tapeContact(:, 1, 2)), [2; 3]));
assert(nnz(tape.tapeContact) == 2 && tape.tapeContactCount == 1);
assert(tape.outerViolationCount == 0);
clearOfTapeEnd = evaluateRun([-0.02, 0.105, 0], task1, cfg);
assert(~any(clearOfTapeEnd.tapeContact, 'all'));
caster = evaluateRun([2, 0.20, 0], task1, cfg);
assert(caster.tapeContact(1, 3, 2));
fprintf('PASS  Tread-edge and caster tape contact, finite tape and event count\n');

edge = evaluateRun([2, 0.11, 0; 2, 0.12, 0; 2, 0.12, 0; 2, -0.12, 0], task1, cfg);
assert(isequal(edge.outerViolation, logical([0, 0; 0, 1; 0, 1; 1, 0])));
assert(edge.outerViolationCount == 2 && edge.dividerCrossingCount == 0);
assert(~any(evaluateRun([11, 0.5, 0.7], task1, cfg).outerViolation));
fprintf('PASS  Both outer boundaries, tangency, and open road ends\n');

y = [-0.20:0.005:0.20, 0.195:-0.005:-0.20]';
dividerPoses = [2 * ones(size(y)), y, zeros(size(y))];
divider = evaluateRun(dividerPoses, task2, cfg);
assert(divider.dividerCrossingCount == 2 && divider.outerViolationCount == 0);
assert(any(divider.tapeContact(:, :, 2), 'all'));
assert(evaluateRun(dividerPoses(1:41, :), task2, cfg).dividerCrossingCount == 0);
assert(evaluateRun([dividerPoses(1:41, :); flipud(dividerPoses(1:40, :))], ...
    task2, cfg).dividerCrossingCount == 0);
dividerPoses(:, 1) = 11;
assert(evaluateRun(dividerPoses, task2, cfg).dividerCrossingCount == 0);
fprintf('PASS  Two completed divider crossings, partial contact and retreat excluded\n');

finishLog = poseLog([9.997, 0, 0], inverseDrive([0.5, 0], cfg), 2, cfg);
beforeFinish = evaluateRun(finishLog(1, :), task1, cfg);
assert(~beforeFinish.finished && isnan(beforeFinish.finishTime));
assert(~evaluateRun(flipud(finishLog), task1, cfg).finished);
assert(evaluateRun([9.995, 0, 0; 10, 0, 0], task1, cfg).finished);
finish = evaluateRun(finishLog, task1, cfg);
assert(finish.finished && numel(finish.finishCrossingTimes) == 1);
assertClose(finish.elapsedTime, 0.02, tol);
assertClose(finish.finishTime, 0.006, tol);
assertClose(finish.finishPose, [10, 0, 0], tol);
fprintf('PASS  Axle finish at %.3f s; elapsed trace time %.3f s\n', ...
    finish.finishTime, finish.elapsedTime);

fprintf('\nAll 10 Phase 1 test groups passed.\n');
end

function poses = poseLog(initial, wheels, steps, cfg)
poses = zeros(steps + 1, 3);
poses(1, :) = initial;
for k = 1:steps
    poses(k + 1, :) = stepDrive(poses(k, :), wheels, cfg);
end
end

function errorMax = assertClose(actual, expected, tolerance)
assert(isequal(size(actual), size(expected)), 'Unexpected array size.');
errorMax = max(abs(actual - expected), [], 'all');
assert(errorMax <= tolerance, 'Maximum error %.16g exceeds %.16g.', errorMax, tolerance);
end
