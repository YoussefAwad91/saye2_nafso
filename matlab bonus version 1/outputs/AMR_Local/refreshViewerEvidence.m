function refreshViewerEvidence()
%REFRESHVIEWEREVIDENCE Export and recheck the final figures from a clean copy.
bundle = fileparts(mfilename('fullpath'));
matches = dir(fullfile(bundle,'runs','*','matched_baseline.mat'));
[~,latest] = max([matches.datenum]);
out = matches(latest).folder;
project = fullfile(out,'MATLAB_AMR');
evidence = fullfile(project,'evidence');
expected = fullfile(evidence,'selected_nominal.mat');
assert(isfile(expected),'Run regression for the selected speeds first.');
isolated = tempname; mkdir(isolated);
copyfile(fullfile(project,'*.m'),isolated);
oldDir = pwd; oldPath = path;
cleanup = onCleanup(@() restore(oldDir,oldPath));
restoredefaultpath; cd(isolated); rehash;
diary(fullfile(out,'viewers_final.log'));
fprintf('Final figures | MATLAB %s | %s\nSource copy: %s\n',version,computer,isolated);
try
    assert(strcmpi(which('plotRunEvidence'),fullfile(isolated,'plotRunEvidence.m')));
    runVisualizationTests(expected,true);
    copyfile(fullfile(isolated,'evidence','*.png'),evidence);
    fprintf('Final exported figures and both playback checks passed.\n');
catch err
    fprintf(2,'%s\n',getReport(err,'extended','hyperlinks','off'));
    rethrow(err);
end
end
function restore(folder,oldPath)
diary off
cd(folder); path(oldPath);
end
