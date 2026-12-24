function verifyMatchedCopy()
%VERIFYMATCHEDCOPY Compare both tasks in an isolated copy after regression.
bundle = fileparts(mfilename('fullpath'));
matches = dir(fullfile(bundle,'runs','*','matched_baseline.mat'));
assert(~isempty(matches),'Run startInDesktop first.');
[~, latest] = max([matches.datenum]);
out = matches(latest).folder;
journal = fullfile(out,'regression_resumed.log');
if ~isfile(journal), journal = fullfile(out,'regression.log'); end
assert(isfile(journal),'Start regression for the matched run first.');
fprintf('Checking the regression transcript for the selected run.\n');
while true
    transcript = fileread(journal);
    starts = strfind(transcript,'Stage regression |');
    if ~isempty(starts), transcript = transcript(starts(end):end); end
    if contains(transcript,'All 31 regression groups and both integrated viewers passed.'), break; end
    assert(~contains(transcript,'Error in '),'Regression stopped. Inspect %s.',journal);
    pause(3);
end
oldDir = pwd; oldPath = path; oldEnv = getenv('AMR_RUN_DIR');
cleanup = onCleanup(@() restore(oldDir,oldPath,oldEnv));
cd(bundle); addpath(bundle); setenv('AMR_RUN_DIR',out);
diary(fullfile(out,'portable.log'));
try
    evidence = fullfile(out,'MATLAB_AMR','evidence');
    selectionFile = fullfile(evidence,'selection.mat');
    selection = load(selectionFile);
    trials = readtable(fullfile(evidence,'speed_trials.csv'));
    final = trials(trials.Selected==1,:);
    assert(height(final)==1 && final.Trial==selection.picked.Trial && ...
        abs(final.Combined_s-selection.picked.Combined_s)<1e-10, ...
        'The selected trial in the CSV does not match the saved metrics.');
    if ~selection.picked.Selected
        selection.picked.Selected = true;
        save(selectionFile,'-struct','selection');
    end
    runLocalPhase5('portable');
catch err
    fprintf(2,'%s\n',getReport(err,'extended','hyperlinks','off'));
    rethrow(err);
end
diary off
project = fullfile(out,'MATLAB_AMR');
for stage = ["baseline","select","regression","portable"]
    name = stage + "_resumed.log";
    if ~isfile(fullfile(out,name)), name = stage + ".log"; end
    copyfile(fullfile(out,name),fullfile(project,'evidence',name));
end
zip(fullfile(out,'MATLAB_AMR_Final.zip'),'MATLAB_AMR',out);
fprintf('Verified package: %s\n',fullfile(out,'MATLAB_AMR_Final.zip'));
end

function restore(oldDir,oldPath,oldEnv)
diary off
cd(oldDir); path(oldPath); setenv('AMR_RUN_DIR',oldEnv);
end
