function exportPhase2Examples()
%EXPORTPHASE2EXAMPLES Export grayscale frames with metric reconstructions.
folder = fileparts(mfilename('fullpath'));
cfg = amrConfig();
cal = cameraCalibration(cfg);
poses = [2.05, 0.07, -0.12; 2.05, -0.20, 0.08];
for task = 1:2
    world = makeWorld(task, cfg);
    frame = renderCamera(poses(task, :), world, cal, cfg);
    lanes = detectLanes(frame, cal, cfg.perception.lane);
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60, 90, 1190, 530]);
    cleanup = onCleanup(@() close(fig));
    layout = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    camera = nexttile(layout);
    imagesc(camera, frame, [0, 255]);
    colormap(camera, gray(256));
    axis(camera, 'image');
    hold(camera, 'on');
    xlabel(camera, 'Column (px)');
    ylabel(camera, 'Row (px)');
    title(camera, sprintf('Task %d camera frame', task));

    ground = nexttile(layout);
    hold(ground, 'on');
    axis(ground, 'equal');
    grid(ground, 'on');
    box(ground, 'on');
    xline(ground, 0, ':', 'Color', [0.43, 0.45, 0.49], 'HandleVisibility', 'off');
    yline(ground, 0, ':', 'Color', [0.43, 0.45, 0.49], 'HandleVisibility', 'off');
    plot(ground, 0, 0, 'ko', 'MarkerFaceColor', 'k', 'DisplayName', 'Rear axle');
    xlabel(ground, 'Forward x from axle (m)');
    ylabel(ground, 'Leftward y from axle (m)');
    title(ground, 'Ground-plane lane centers');

    names = {'current', 'left', 'right'};
    labels = {'Current lane', 'Left lane', 'Right lane'};
    colors = [0.02, 0.52, 0.73; 0.84, 0.31, 0.09; 0.53, 0.26, 0.68];
    for k = 1:numel(names)
        lane = lanes.(names{k});
        if lane.available
            color = colors(k, :);
            plot(camera, lane.pixels(:, 1), lane.pixels(:, 2), '.', 'Color', color, 'MarkerSize', 10);
            plot(ground, lane.ground(:, 1), lane.ground(:, 2), '.', 'Color', color, ...
                'MarkerSize', 10, 'HandleVisibility', 'off');
            x = [0, max(lane.ground(:, 1))];
            plot(ground, x, -lane.lateralOffset + tan(lane.headingError) * x, ...
                '-', 'Color', color, 'LineWidth', 1.5, 'DisplayName', labels{k});
        end
    end
    legend(ground, 'Location', 'best');
    set([camera, ground], 'FontSize', 11);
    exportgraphics(fig, fullfile(folder, sprintf('phase2_task%d_perception.png', task)), ...
        'Resolution', 155);
    clear cleanup
end
end
