function resumeMatchedRun()
%RESUMEMATCHEDRUN Continue the latest verified baseline in this project.
bundle=fileparts(mfilename('fullpath'));
matches=dir(fullfile(bundle,'runs','*','matched_baseline.mat'));
assert(~isempty(matches),'No matched baseline. Use startInDesktop first.');
[~,latest]=max([matches.datenum]); out=matches(latest).folder;
oldFolder=pwd; oldPath=path; oldEnv=getenv('AMR_RUN_DIR');
cleanup=onCleanup(@() restore(oldFolder,oldPath,oldEnv));
setenv('AMR_RUN_DIR',out);
addpath(bundle);
for stage=["select","regression"]
    cd(bundle); clear amrConfig; rehash;
    if stage=="select" && isfile(fullfile(out,'MATLAB_AMR','evidence','selection.mat'))
        continue
    end
    diary(fullfile(out,stage+"_resumed.log"));
    try
        runLocalPhase5(char(stage));
    catch ex
        fprintf(2,'%s\n',getReport(ex,'extended','hyperlinks','off'));
        diary off
        rethrow(ex);
    end
    diary off
end
end
function restore(folder,oldPath,oldEnv)
cd(folder); path(oldPath); setenv('AMR_RUN_DIR',oldEnv);
end
