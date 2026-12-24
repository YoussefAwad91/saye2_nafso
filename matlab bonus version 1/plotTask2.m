function fig = plotTask2(result)
%PLOTTASK2 Plot offline course geometry and the sensor-driven mission trace.
trace = result.trace;
world = result.world;
cfg = amrConfig();
blue = [0.05, 0.37, 0.62];
teal = [0.06, 0.49, 0.42];
orange = [0.85, 0.31, 0.08];
starts = trace.changeStart;
stops = trace.changeComplete;
fig = figure('Name', 'MATLAB AMR | Autonomous Task 2', 'Color', 'w', ...
    'Position', [70, 50, 1180, 780]);
layout = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, 'Autonomous Task 2');

ax = nexttile(layout, [1, 2]);
hold(ax, 'on');
for k = 1:size(world.tape, 1)
    rect(ax, world.tape(k, :), [0.12, 0.13, 0.15]);
end
for k = 1:size(world.obstacles, 1)
    rect(ax, world.obstacles(k, :), [0.65, 0.33, 0.20]);
end
plot(ax, trace.pose(:, 1), trace.pose(:, 2), 'Color', blue, 'LineWidth', 1.7, ...
    'DisplayName', 'Rear axle');
maneuvers = trace.pose(:, 2);
maneuvers(~trace.changeActive) = NaN;
plot(ax, trace.pose(:, 1), maneuvers, 'Color', orange, 'LineWidth', 2, ...
    'DisplayName', 'Avoidance maneuver');
plot(ax, trace.pose(starts, 1), trace.pose(starts, 2), 'o', 'Color', teal, ...
    'MarkerFaceColor', teal, 'DisplayName', 'Maneuver start');
xline(ax, world.finishX, '--', 'Finish', 'Color', teal, 'HandleVisibility', 'off');
xlim(ax, world.x + [-0.12, 0.35]);
ylim(ax, world.y + [-0.13, 0.13]);
box(ax, 'on');
grid(ax, 'on');
xlabel(ax, 'World x (m)');
ylabel(ax, 'World y (m)');
title(ax, 'Track and rear-axle trajectory');
legend(ax, 'Location', 'southoutside', 'NumColumns', 3);

ax = nexttile(layout);
finite = isfinite(trace.range);
plot(ax, trace.time(finite), trace.range(finite), '.', 'Color', blue);
hold(ax, 'on');
plot(ax, trace.time(trace.detected), trace.range(trace.detected), '.', 'Color', orange);
yline(ax, cfg.perception.obstacleThreshold, '--', 'Detection threshold', 'Color', teal);
ylabel(ax, 'Finite return (m)');
timeAxes(ax, trace.time, 'Forward range sensor');

ax = nexttile(layout);
stairs(ax, trace.time, trace.targetLane, 'Color', blue, 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, trace.time(starts), trace.targetLane(starts), 'o', 'Color', teal, ...
    'MarkerFaceColor', teal, 'DisplayName', 'Start');
plot(ax, trace.time(stops), trace.targetLane(stops), 's', 'Color', orange, ...
    'MarkerFaceColor', orange, 'DisplayName', 'Complete');
yline(ax, [0, 1], ':', 'Color', [0.52, 0.52, 0.52], 'HandleVisibility', 'off');
yticks(ax, 0:1);
yticklabels(ax, {'Right', 'Left'});
ylim(ax, [-0.22, 1.22]);
timeAxes(ax, trace.time, 'Mission target');

ax = nexttile(layout);
referenceRows = isfinite(trace.referenceLateral);
plot(ax, trace.time(referenceRows), trace.referenceLateral(referenceRows), '.', 'Color', blue);
hold(ax, 'on');
plot(ax, trace.time(referenceRows), trace.estimatedLateral(referenceRows), '.', 'Color', orange);
ylabel(ax, 'Displacement (m)');
legend(ax, 'Quintic reference', 'Odometry estimate', 'Location', 'best');
timeAxes(ax, trace.time, 'Lateral maneuver tracking');

ax = nexttile(layout);
yyaxis(ax, 'left');
stairs(ax, trace.time, trace.velocity(:, 1), 'Color', blue);
ylabel(ax, 'Speed (m/s)');
yyaxis(ax, 'right');
stairs(ax, trace.time, trace.velocity(:, 2), 'Color', orange);
ylabel(ax, 'Yaw rate (rad/s)');
timeAxes(ax, trace.time, 'Drive velocity');
end

function rect(ax, bounds, color)
patch(ax, bounds([1, 2, 2, 1]), bounds([3, 3, 4, 4]), color, ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function timeAxes(ax, time, heading)
xlim(ax, [time(1), time(end)]);
grid(ax, 'on');
xlabel(ax, 'Simulation time (s)');
title(ax, heading);
end
