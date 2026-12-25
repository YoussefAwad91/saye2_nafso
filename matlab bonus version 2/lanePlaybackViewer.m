function fig = lanePlaybackViewer(result)
%LANEPLAYBACKVIEWER Interactive playback of an existing autonomous run.
% Drawing and the wall-clock player begin after the simulator returns.
trace = result.trace;
recording = result.playback;
world = result.world;
cfg = recording.config;
cameraRows = latestSampleRows(recording.cameraFrames);
rangeRows = latestSampleRows(recording.rangeFrames);
assert(cameraRows(1) == 1 && rangeRows(1) == 1, 'Playback requires initial sensor samples.');
duration = trace.time(end);
dt = cfg.sim.dt;

bg = [0.94, 0.96, 0.98];
textColor = [0.12, 0.19, 0.27];
fig = figure('Name', sprintf('MATLAB AMR | Task %d playback', world.task), ...
    'NumberTitle', 'off', 'Color', bg, 'Units', 'normalized', ...
    'Position', [0.055, 0.08, 0.89, 0.84], 'MenuBar', 'none', 'ToolBar', 'none', ...
    'Tag', 'LanePlaybackViewer');
label([0.03, 0.950, 0.94, 0.037], sprintf('Autonomous Task %d  |  3D playback', world.task), ...
    15, 'bold');
status = label([0.03, 0.905, 0.94, 0.039], '', 10, 'normal');
status.Tag = 'PlaybackStatus';

mainAx = newAxes([0.030, 0.365, 0.625, 0.520], 'PerspectiveAxes');
followAx = newAxes([0.674, 0.624, 0.298, 0.261], 'ChaseAxes');
overviewAx = newAxes([0.030, 0.100, 0.942, 0.235], 'OverviewAxes');
scene(1) = buildLaneScene3D(mainAx, world, cfg, false);
scene(2) = buildLaneScene3D(followAx, world, cfg, true);
scene(3) = buildLaneScene3D(overviewAx, world, cfg, false);

formatScene(mainAx, world);
light(mainAx, 'Position', [-3, -4, 8], 'Style', 'infinite');
camproj(mainAx, 'perspective');
campos(mainAx, [mean(world.x)-3.0, -6.8, 4.8]);
camtarget(mainAx, [mean(world.x), 0, 0]);
camup(mainAx, [0, 0, 1]);
camva(mainAx, 41);
mainAx.XTick = 0:2:10;
mainAx.YTick = [-2, 0, 2];
mainAx.ZTick = [];
mainAx.Interactions = [rotateInteraction, zoomInteraction];
axtoolbar(mainAx, {'rotate', 'zoomin', 'zoomout', 'restoreview'});
viewTitle(mainAx, 'Interactive perspective');

formatScene(followAx, world);
light(followAx, 'Position', [-3, -4, 8], 'Style', 'infinite');
camproj(followAx, 'perspective');
camva(followAx, 34);
axis(followAx, 'off');
followAx.Interactions = [];
viewTitle(followAx, 'Robot-following view  |  Orange rays hit');

overviewAx.Position = [0.044, 0.26, 0.913, 0.60];
daspect(overviewAx, [1, 1, 1]);
box(overviewAx, 'on');
view(overviewAx, 2);
camproj(overviewAx, 'orthographic');
xlim(overviewAx, world.x + [-0.32, 0.37]);
ylim(overviewAx, world.y + [-0.21, 0.24]);
xticks(overviewAx, world.x(1):world.x(end));
overviewAx.Interactions = [panInteraction, zoomInteraction];
axtoolbar(overviewAx, {'pan', 'zoomin', 'zoomout', 'restoreview'});
xlabel(overviewAx, 'World x (m)');
ylabel(overviewAx, 'World y (m)');
viewTitle(overviewAx, 'Top-down overview');

cameraAx = newAxes([0.674, 0.365, 0.298, 0.237], 'OnboardAxes');
imageHandle = imagesc(cameraAx, recording.cameraFrames{1}, [0, 255]);
imageHandle.Tag = 'OnboardImage';
axis(cameraAx, 'image');
axis(cameraAx, 'off');
colormap(cameraAx, gray(256));
cameraAx.Position = [0.04, 0.04, 0.92, 0.83];
cameraTitle = viewTitle(cameraAx, 'Onboard camera');
cameraAx.Interactions = [];

play = control('togglebutton', [0.030, 0.027, 0.085, 0.043], 'Play', 'PlaybackPlay', @togglePlay);
control('pushbutton', [0.123, 0.027, 0.084, 0.043], 'Restart', 'PlaybackRestart', @restart);
seek = control('slider', [0.224, 0.033, 0.520, 0.031], '', 'PlaybackSeek', @seekTime);
seek.Min = 0;
seek.Max = max(dt, duration);
seek.SliderStep = min(1, [dt, 1] / seek.Max);
seek.Tooltip = 'Seek to simulation time';
label([0.765, 0.027, 0.097, 0.039], 'Playback speed', 10, 'normal');
speed = control('popupmenu', [0.867, 0.027, 0.101, 0.043], ...
    {'0.25x', '0.5x', '1x', '2x', '4x', '8x'}, 'PlaybackSpeed', @changeSpeed);
speed.Value = 3;
rates = [0.25, 0.5, 1, 2, 4, 8];
rate = 1;
playhead = 0;
lastClock = [];
shownRow = 0;
shownCamera = 0;
shownRange = 0;

player = timer('Name', 'MATLAB AMR playback', 'ExecutionMode', 'fixedSpacing', ...
    'Period', 0.033, 'TimerFcn', @advance);
fig.DeleteFcn = @deletePlayer;
drawFrame();
if strcmp(fig.Visible, 'on') && duration > 0
    play.Value = 1;
    togglePlay(play, []);
end

    function ax = newAxes(position, tag)
        panel = uipanel('Parent', fig, 'Units', 'normalized', 'Position', position, ...
            'BackgroundColor', 'white', 'BorderType', 'line', ...
            'HighlightColor', [0.79, 0.83, 0.88]);
        ax = axes('Parent', panel, 'Units', 'normalized', 'Position', [0.06, 0.15, 0.88, 0.71], ...
            'Color', 'white', 'Tag', tag, 'FontSize', 9, 'ClippingStyle', 'rectangle');
    end

    function component = viewTitle(ax, content)
        component = uicontrol(ax.Parent, 'Style', 'text', 'Units', 'normalized', ...
            'Position', [0.03, 0.893, 0.94, 0.082], 'String', content, ...
            'FontSize', 10, 'FontWeight', 'bold', 'HorizontalAlignment', 'left', ...
            'BackgroundColor', 'white', 'ForegroundColor', textColor);
    end

    function component = label(position, content, fontSize, weight)
        component = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
            'Position', position, 'String', content, 'FontSize', fontSize, ...
            'FontWeight', weight, 'HorizontalAlignment', 'left', ...
            'BackgroundColor', bg, 'ForegroundColor', textColor);
    end

    function component = control(style, position, content, tag, callback)
        component = uicontrol(fig, 'Style', style, 'Units', 'normalized', ...
            'Position', position, 'String', content, 'FontSize', 10, ...
            'ForegroundColor', textColor, 'Tag', tag, 'Callback', callback);
    end

    function togglePlay(button, ~)
        if button.Value && duration > 0
            if playhead >= duration
                playhead = 0;
                drawFrame();
            end
            play.String = 'Pause';
            lastClock = tic;
            if strcmp(player.Running, 'off')
                start(player);
            end
        else
            pausePlayer();
        end
    end

    function restart(~, ~)
        playhead = 0;
        drawFrame();
        if play.Value
            lastClock = tic;
        end
    end

    function seekTime(slider, ~)
        playhead = min(duration, slider.Value);
        drawFrame();
        if play.Value
            lastClock = tic;
        end
    end

    function changeSpeed(menu, ~)
        if play.Value
            advance([], []);
        end
        rate = rates(menu.Value);
    end

    function advance(~, ~)
        if ~isgraphics(fig) || ~play.Value
            return
        end
        playhead = min(duration, playhead + rate * toc(lastClock));
        lastClock = tic;
        drawFrame();
        if playhead >= duration
            pausePlayer();
        end
    end

    function pausePlayer()
        stop(player);
        play.Value = 0;
        play.String = 'Play';
    end

    function deletePlayer(~, ~)
        if isvalid(player)
            stop(player);
            delete(player);
        end
    end

    function drawFrame()
        row = min(numel(trace.time), floor(playhead / dt + 1e-8) + 1);
        seek.Value = playhead;
        if row == shownRow
            return
        end
        shownRow = row;
        pose = trace.pose(row, :);
        robotMatrix = makehgtform('translate', [pose(1:2), cfg.robot.axleHeight]) ...
            * makehgtform('zrotate', pose(3));
        wheelAngles = recording.wheelAngles(row, :);
        wheelRadiusHeight = cfg.robot.axleHeight;
        for viewIndex = 1:numel(scene)
            scene(viewIndex).robot.Matrix = robotMatrix;
            for k = 1:2
                wheelY = (3 - 2*k) * cfg.robot.track / 2;
                scene(viewIndex).wheels(k).Matrix = makehgtform('translate', [0, wheelY, 0]) ...
                    * makehgtform('yrotate', wheelAngles(k));
            end
        end
        level = cfg.road.tapeThickness + 0.001;
        set(scene(3).trail, 'XData', trace.pose(1:row, 1), 'YData', trace.pose(1:row, 2), ...
            'ZData', repmat(level, row, 1));
        cameraPosition = robotMatrix * [-0.47; -0.29; 0.34 - wheelRadiusHeight; 1];
        cameraTarget = robotMatrix * [0.17; 0; 0.045 - wheelRadiusHeight; 1];
        campos(followAx, cameraPosition(1:3)');
        camtarget(followAx, cameraTarget(1:3)');
        camup(followAx, [0, 0, 1]);

        cameraRow = cameraRows(row);
        if cameraRow ~= shownCamera
            imageHandle.CData = recording.cameraFrames{cameraRow};
            cameraTitle.String = sprintf('Onboard camera  |  %.2f s', trace.time(cameraRow));
            shownCamera = cameraRow;
        end
        rangeRow = rangeRows(row);
        packet = recording.rangeFrames{rangeRow};
        if rangeRow ~= shownRange
            for viewIndex = 1:numel(scene)
                drawRaySegments(scene(viewIndex).hit, packet.origin, packet.endpoints(packet.hits, :));
                drawRaySegments(scene(viewIndex).miss, packet.origin, packet.endpoints(~packet.hits, :));
            end
            shownRange = rangeRow;
        end

        mode = strrep(recording.modes{row}, '_', ' ');
        if strcmp(mode, 'stopped')
            mode = [mode, ' (', strrep(result.controller.reason, '_', ' '), ')'];
        end
        if world.task == 2
            lanes = {'right', 'left'};
            mode = sprintf('%s  |  target %s', mode, lanes{1 + trace.targetLane(row)});
            phase = recording.missionPhases{row};
            if ~isempty(phase)
                mode = [mode, '  |  ', phase];
            end
        end
        rangeText = 'no return';
        if packet.obstacle.valid
            rangeText = sprintf('%.2f m', packet.obstacle.distance);
        end
        detected = 'clear';
        if packet.obstacle.detected
            detected = 'detected';
        end
        status.String = sprintf('%.2f / %.2f s   |   %.3f m/s   |   obstacle %s (%s)   |   %s', ...
            trace.time(row), duration, trace.velocity(row, 1), detected, rangeText, mode);
        drawnow limitrate nocallbacks
    end
end

function rows = latestSampleRows(frames)
rows = (1:numel(frames))';
rows(cellfun('isempty', frames)) = 0;
rows = cummax(rows);
end

function formatScene(ax, world)
xlim(ax, world.floor(1:2));
ylim(ax, world.floor(3:4));
zlim(ax, [-0.12, 0.65]);
daspect(ax, [1, 1, 1]);
axis(ax, 'vis3d');
box(ax, 'on');
set(ax, 'ZTick', [0, 0.2, 0.4, 0.6], 'Layer', 'top');
end

function drawRaySegments(handle, origin, endpoints)
numRays = size(endpoints, 1);
segments = reshape([repmat(origin, numRays, 1), endpoints, NaN(numRays, 3)]', 3, [])';
set(handle, 'XData', segments(:, 1), 'YData', segments(:, 2), 'ZData', segments(:, 3));
end
