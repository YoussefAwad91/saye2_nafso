function fig = plotWorld(world, cfg, pose)
%PLOTWORLD Draw a metre-scaled top-down world with a robot detail view.
if nargin < 3
    pose = world.spawn;
end
fig = figure('Name', sprintf('MATLAB AMR | Task %d', world.task), ...
    'Color', 'w', 'Position', [70, 80, 1250, 660]);
layout = tiledlayout(fig, 2, 1, 'Padding', 'compact', 'TileSpacing', 'compact');
ax = nexttile(layout);
drawScene(ax, world, cfg, pose);
xlim(ax, world.x + [-0.25, 0.25]);
ylim(ax, world.y + [-0.22, 0.22]);
xticks(ax, world.x(1):world.x(2));
xlabel(ax, 'World x (m)');
ylabel(ax, 'World y (m)');
title(ax, sprintf('Task %d road', world.task));

detail = nexttile(layout);
drawScene(detail, world, cfg, pose);
xlim(detail, pose(1) + [-0.27, 0.37]);
ylim(detail, pose(2) + [-0.26, 0.26]);
xlabel(detail, 'World x (m)');
ylabel(detail, 'World y (m)');
title(detail, 'Robot detail');
end

function drawScene(ax, world, cfg, pose)
hold(ax, 'on');
box(ax, 'on');
axis(ax, 'equal');
drawBox(ax, world.floor, [0.93, 0.94, 0.95]);
drawBox(ax, [world.x, world.y], [0.80, 0.82, 0.84]);
for k = 1:size(world.tape, 1)
    drawBox(ax, world.tape(k, :), [0, 0, 0]);
end
for k = 1:size(world.obstacles, 1)
    drawBox(ax, world.obstacles(k, :), [0.68, 0.31, 0.14]);
end
plot(ax, [world.finishX, world.finishX], world.y, '--', ...
    'Color', [0.02, 0.42, 0.31], 'LineWidth', 1.5);
text(ax, world.finishX - 0.03, world.y(2) + 0.05, 'Finish', ...
    'HorizontalAlignment', 'right', 'Clipping', 'on');

shape = robotGeometry(pose, cfg);
colors = [0.14, 0.39, 0.70; 0.20, 0.22, 0.26; 0.20, 0.22, 0.26];
for k = 1:size(shape.polygons, 3)
    vertices = shape.polygons(:, :, k);
    patch(ax, vertices(:, 1), vertices(:, 2), colors(k, :), 'EdgeColor', 'none');
end
theta = linspace(0, 2*pi, 80);
patch(ax, shape.casterCenter(1) + shape.casterRadius * cos(theta), ...
    shape.casterCenter(2) + shape.casterRadius * sin(theta), [0.72, 0.77, 0.83], ...
    'EdgeColor', [0.18, 0.27, 0.35]);
rearCenters = mean(shape.tread, 1);
plot(ax, squeeze(rearCenters(1, 1, :)), squeeze(rearCenters(1, 2, :)), ...
    '-', 'Color', [0.65, 0.81, 0.97], 'LineWidth', 1);
plot(ax, pose(1), pose(2), '.', 'Color', 'w', 'MarkerSize', 9);
set(ax, 'Layer', 'top', 'FontSize', 11);
end

function drawBox(ax, box, color)
patch(ax, box([1, 2, 2, 1]), box([3, 3, 4, 4]), color, 'EdgeColor', 'none');
end
