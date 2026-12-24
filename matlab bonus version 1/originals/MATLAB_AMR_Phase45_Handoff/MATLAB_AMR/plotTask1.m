function fig = plotTask1(result)
%PLOTTASK1 Plot the offline trajectory, odometry, tracking and drive commands.
cfg = amrConfig();
trace = result.trace;
time = trace.time;
local = task1TruthInLocalFrame(trace.pose);
updates = trace.odometryUpdate;
cameraRows = isfinite(trace.cameraOffset);
blue = [0.04, 0.37, 0.61];
orange = [0.81, 0.33, 0.10];
teal = [0.04, 0.47, 0.40];
fig = figure('Name', 'MATLAB AMR | Autonomous Task 1', 'Color', 'w', ...
    'Position', [60, 55, 1240, 810]);
layout = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, sprintf('Task 1 with %.0f cm initial lateral offset', ...
    100 * (trace.pose(1, 2) - result.world.laneCenters(1))));

ax = nexttile(layout);
plot(ax, trace.pose(:, 1), trace.pose(:, 2), 'Color', blue, 'LineWidth', 1.5);
yline(ax, result.world.y, ':', 'Color', [0.35, 0.35, 0.35]);
xline(ax, result.world.finishX, '--', 'Finish', 'Color', teal);
ylim(ax, result.world.y + [-0.03, 0.03]);
grid(ax, 'on');
xlabel(ax, 'World x (m)');
ylabel(ax, 'World y (m)');
title(ax, 'Rear-axle trajectory');

ax = nexttile(layout);
yyaxis(ax, 'left');
xTrue = plot(ax, time, local(:, 1), 'Color', blue, 'LineWidth', 1.5);
hold(ax, 'on');
xEst = plot(ax, time(updates), trace.estimate(updates, 1), '--', 'Color', blue);
ylabel(ax, 'Local x (m)');
yyaxis(ax, 'right');
yTrue = plot(ax, time, local(:, 2), 'Color', orange, 'LineWidth', 1.5);
yEst = plot(ax, time(updates), trace.estimate(updates, 2), '--', 'Color', orange);
ylabel(ax, 'Local y (m)');
setupTime(ax, time, 'Local position');
legend(ax, [xTrue, xEst, yTrue, yEst], 'Actual x', 'Estimated x', 'Actual y', 'Estimated y', ...
    'Location', 'best', 'NumColumns', 2);

ax = nexttile(layout);
plot(ax, time, local(:, 3), 'Color', blue, 'LineWidth', 1.6);
hold(ax, 'on');
plot(ax, time(updates), trace.estimate(updates, 3), '--', 'Color', orange);
legend(ax, 'Actual', 'Estimated', 'Location', 'best');
ylabel(ax, 'Yaw (rad)');
setupTime(ax, time, 'Local heading');

ax = nexttile(layout);
plot(ax, time, trace.pose(:, 2) - result.world.laneCenters(1), 'Color', blue, 'LineWidth', 1.5);
hold(ax, 'on');
plot(ax, time(cameraRows), trace.cameraOffset(cameraRows), '.', 'Color', orange, 'MarkerSize', 5);
blind = find(trace.finishSegment, 1);
if ~isempty(blind)
    xline(ax, time(blind), '--', 'IMU finish', 'Color', teal, 'HandleVisibility', 'off');
end
legend(ax, 'Actual', 'Camera', 'Location', 'best');
ylabel(ax, 'Left of center (m)');
setupTime(ax, time, 'Lateral tracking error');

ax = nexttile(layout);
stairs(ax, time, trace.velocity(:, 1), 'Color', blue, 'LineWidth', 1.5);
ylim(ax, [0, cfg.control.cruiseSpeed * 1.15]);
ylabel(ax, 'Speed (m/s)');
setupTime(ax, time, 'Forward velocity');

ax = nexttile(layout);
yyaxis(ax, 'left');
stairs(ax, time, trace.velocity(:, 2), 'Color', blue, 'LineWidth', 1.5);
ylim(ax, [-1, 1] * cfg.control.maxAngularSpeed * 1.15);
ylabel(ax, 'Yaw rate (rad/s)');
yyaxis(ax, 'right');
acceleration = diff([0; trace.velocity(:, 2)]) / cfg.sim.dt;
stairs(ax, time, acceleration, 'Color', orange);
ylim(ax, [-1, 1] * cfg.control.maxAngularAcceleration * 1.15);
ylabel(ax, 'Yaw acceleration (rad/s²)');
setupTime(ax, time, 'Steering velocity and slew');
end

function setupTime(ax, time, heading)
xlim(ax, [time(1), time(end)]);
grid(ax, 'on');
xlabel(ax, 'Simulation time (s)');
title(ax, heading);
end
