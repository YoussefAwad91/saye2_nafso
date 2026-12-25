function runVisualizationTests(baselineFile, writePreviews)
%RUNVISUALIZATIONTESTS Verify both animated runs and write two viewer previews.
% Optional baseline MAT-file holds task1/task2. Pass false to keep saved previews.
if nargin < 1
    baselineFile = '';
end
if nargin < 2
    writePreviews = true;
end
if isempty(baselineFile)
    baseline.task1 = legacy.runTask1();
    baseline.task2 = legacy.runTask2();
else
    baseline = load(baselineFile, 'task1', 'task2');
end
defaultVisibility = get(groot, 'DefaultFigureVisible');
set(groot, 'DefaultFigureVisible', 'off');
restoreVisibility = onCleanup(@() set(groot, 'DefaultFigureVisible', defaultVisibility));
folder = fullfile(fileparts(mfilename('fullpath')), 'evidence');
if writePreviews && ~isfolder(folder), mkdir(folder); end
fprintf('MATLAB AMR interactive 3D verification\nMATLAB %s (%s)\n\n', version, computer);

for task = 1:2
    if task == 1
        [fig, result, performance, evidence] = legacy.animateTask1();
        expected = baseline.task1;
        selectedTime = 14;
    else
        [fig, result, performance, evidence] = legacy.animateTask2();
        expected = baseline.task2;
        activeHit = find(result.trace.changeActive & result.trace.detected, 1, 'first');
        selectedTime = result.trace.time(activeHit);
    end
    closeViewer = onCleanup(@() delete([fig, performance, evidence]));
    assert(isequaln(rmfield(result, 'playback'), expected), ...
        'Task %d traces or independent evaluation differ from baseline.', task);
    assert(result.score.finished && result.score.collisionCount == 0 && ...
        result.score.outerViolationCount == 0);
    if task == 1
        assert(result.score.finishTime == expected.score.finishTime && result.score.tapeContactCount == 0);
    else
        assert(result.score.finishTime == expected.score.finishTime);
        assert(result.metrics.completedChanges == 2 && result.metrics.dividerCrossings == 2 ...
            && result.metrics.dividerTapeContacts == 6 && result.metrics.outerTapeContacts == 0);
    end
    fprintf('PASS  Task %d trace, estimator, controller, metrics and evaluator match baseline exactly\n', task);
    fprintf('      Actual finish %.4f s | Collisions %d | Tape contacts %d | Outer violations %d\n', ...
        result.score.finishTime, result.score.collisionCount, result.score.tapeContactCount, ...
        result.score.outerViolationCount);

    verifyEvidence(evidence, result);
    verifyViews(fig, result, selectedTime);
    fig.Visible = 'on';
    drawnow
    screenshot = getframe(fig);
    assert(~isempty(screenshot.cdata));
    if writePreviews
        exportgraphics(performance, fullfile(folder, sprintf('task%d_performance.png',task)), 'Resolution',145);
        exportgraphics(evidence, fullfile(folder, sprintf('task%d_measurements.png',task)), 'Resolution',145);
        imwrite(screenshot.cdata, fullfile(folder, sprintf('task%d_playback_3d.png', task)));
    end
    clear closeViewer
    assert(~isgraphics(fig));
    fprintf('PASS  Task %d geometry, camera/range samples, transforms and playback controls\n\n', task);
end

[~, products] = matlab.codetools.requiredFilesAndProducts( ...
    {'runVisualizationTests.m', which('legacy.animateTask1'), which('legacy.animateTask2')});
assert(isequal({products.Name}, {'MATLAB'}));
fprintf('Both interactive viewers verified in base MATLAB.\n');
if writePreviews
    fprintf('Both preview images saved.\n');
end
end

function verifyViews(fig, result, selectedTime)
cfg = result.playback.config;
trace = result.trace;
perspective = findobj(fig, 'Tag', 'PerspectiveAxes');
follow = findobj(fig, 'Tag', 'ChaseAxes');
overview = findobj(fig, 'Tag', 'OverviewAxes');
onboard = findobj(fig, 'Tag', 'OnboardImage');
seek = findobj(fig, 'Tag', 'PlaybackSeek');
play = findobj(fig, 'Tag', 'PlaybackPlay');
speed = findobj(fig, 'Tag', 'PlaybackSpeed');
restart = findobj(fig, 'Tag', 'PlaybackRestart');
status = findobj(fig, 'Tag', 'PlaybackStatus');

assert(strcmp(perspective.Projection, 'perspective') && strcmp(follow.Projection, 'perspective'));
assert(strcmp(overview.Projection, 'orthographic') && overview.View(2) == 90);
assert(numel(findobj(perspective, 'Tag', 'Tape')) == result.world.task + 1);
obstacles = findobj(perspective, 'Tag', 'Obstacle');
assert(numel(obstacles) == 2 * (result.world.task == 2));
if ~isempty(obstacles)
    centers = arrayfun(@(p) mean(p.Vertices(:, 1)), obstacles);
    assert(max(abs(sort(centers(:)) - [4; 8])) < 1e-12);
end

initialFollow = follow.CameraPosition;
camorbit(perspective, 6, 2, 'camera');
camzoom(perspective, 1.10);
userPosition = perspective.CameraPosition;
userZoom = perspective.CameraViewAngle;
seek.Value = selectedTime;
feval(seek.Callback, seek, []);
assert(isequal(perspective.CameraPosition, userPosition) && perspective.CameraViewAngle == userZoom);
assert(norm(follow.CameraPosition - initialFollow) > 0.1);

row = find(trace.time <= selectedTime + 1e-9, 1, 'last');
axle = findobj(perspective, 'Tag', 'RobotAxleTransform');
expectedPosition = [trace.pose(row, 1:2), cfg.robot.axleHeight];
assert(max(abs(axle.Matrix(1:3, 4)' - expectedPosition)) < 1e-12);
assert(abs(atan2(axle.Matrix(2, 1), axle.Matrix(1, 1)) - trace.pose(row, 3)) < 1e-12);
wheels = findobj(perspective, 'Tag', 'WheelSpinTransform');
for wheel = reshape(wheels, 1, [])
    matrix = wheel.Matrix;
    k = 1 + (matrix(2, 4) < 0);
    angle = result.playback.wheelAngles(row, k);
    assert(abs(matrix(1, 1) - cos(angle)) < 1e-12 && abs(matrix(1, 3) - sin(angle)) < 1e-12);
end

camRows = find(~cellfun('isempty', result.playback.cameraFrames(1:row)));
rangeRows = find(~cellfun('isempty', result.playback.rangeFrames(1:row)));
assert(all(diff(camRows) == 5) && isequal(camRows, rangeRows));
cameraRow = camRows(end);
rangeRow = rangeRows(end);
cal = cameraCalibration(cfg);
expectedImage = renderCamera(trace.pose(cameraRow, :), result.world, cal, cfg);
assert(isequal(onboard.CData, result.playback.cameraFrames{cameraRow}, expectedImage));
packet = result.playback.rangeFrames{rangeRow};
[reading, ~, rays] = simulateRange(trace.pose(rangeRow, :), result.world, cfg);
assert(packet.obstacle.distance == reading.distance && nnz(packet.hits) + nnz(~packet.hits) == 5);
assert(isequal(packet.origin, rays.origin) && isequal(packet.endpoints, rays.endpoints));
hitLine = findobj(perspective, 'Tag', 'RangeHit');
missLine = findobj(perspective, 'Tag', 'RangeMiss');
assert(isequal(reshape(hitLine.XData(2:3:end), [], 1), packet.endpoints(packet.hits, 1)));
assert(isequal(reshape(missLine.XData(2:3:end), [], 1), packet.endpoints(~packet.hits, 1)));
if result.world.task == 2
    assert(packet.obstacle.detected && contains(status.String, 'obstacle detected') && ...
        contains(status.String, 'avoiding') && contains(status.String, 'target left'));
else
    assert(~packet.obstacle.detected && contains(status.String, 'tracking'));
end

seek.Value = trace.time(end);
feval(seek.Callback, seek, []);
assert(contains(status.String, 'stopped (finished)'));
feval(restart.Callback, restart, []);
assert(seek.Value == 0);
speed.Value = 6;
feval(speed.Callback, speed, []);
play.Value = 1;
feval(play.Callback, play, []);
deadline = tic;
while seek.Value == 0 && toc(deadline) < 2
    pause(0.05);
end
assert(seek.Value > 0 && strcmp(play.String, 'Pause'));
play.Value = 0;
feval(play.Callback, play, []);
pausedTime = seek.Value;
pause(0.10);
assert(seek.Value == pausedTime && strcmp(play.String, 'Play'));
speed.Value = 3;
feval(speed.Callback, speed, []);
camorbit(perspective, -6, -2, 'camera');
camzoom(perspective, 1 / 1.10);
seek.Value = selectedTime;
feval(seek.Callback, seek, []);
end

function verifyEvidence(fig,result)
t = result.trace;
if result.world.task==2, k=find(t.changeStart,1); else, k=find(t.time>=2,1); end
k=find(~cellfun(@isempty,result.playback.cameraFrames(1:k)),1,'last');
imageObject=findobj(fig,'Type','image');
assert(isscalar(imageObject) && isequal(imageObject.CData,result.playback.cameraFrames{k}));
cfg=result.playback.config;
lanes=detectLanes(imageObject.CData,cameraCalibration(cfg),cfg.perception.lane);
assert(lanes.current.available);
for role={'current','left','right'}
    lane=lanes.(role{1});
    overlay=findobj(fig,'Type','line','Tag',role{1});
    if lane.available
        assert(isscalar(overlay) && isequal([overlay.XData(:),overlay.YData(:)],lane.pixels));
    else
        assert(isempty(overlay));
    end
end
estimated=findobj(fig,'Tag','EstimatedPath');
assert(isscalar(estimated) && isequal([estimated.XData(:),estimated.YData(:)],t.estimate(t.odometryUpdate,1:2)));
end
