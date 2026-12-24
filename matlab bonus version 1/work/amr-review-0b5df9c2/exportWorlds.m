function exportWorlds()
%EXPORTWORLDS Regenerate both PNGs alongside the MATLAB source files.
folder = fileparts(mfilename('fullpath'));
cfg = amrConfig();
for task = 1:2
    fig = plotWorld(makeWorld(task, cfg), cfg);
    cleanup = onCleanup(@() close(fig));
    exportgraphics(fig, fullfile(folder, sprintf('task%d_world.png', task)), 'Resolution', 160);
    clear cleanup
end
end
