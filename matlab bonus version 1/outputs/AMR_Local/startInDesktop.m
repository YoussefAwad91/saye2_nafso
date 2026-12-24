function startInDesktop()
%STARTINDESKTOP Use the currently signed-in local MATLAB desktop for baseline.
bundle=fileparts(mfilename('fullpath'));
parent=fullfile(bundle,'runs');
if ~isfolder(parent), mkdir(parent); end
out=tempname(parent); mkdir(out);
oldDir=pwd; oldPath=path; oldEnv=getenv('AMR_RUN_DIR');
reset=onCleanup(@() restore(oldDir,oldPath,oldEnv));
setenv('AMR_RUN_DIR',out);
fprintf('Saving run to %s\n',out);
cd(bundle); addpath(bundle);
for stage=["baseline","select","regression","portable"]
    cd(bundle); clear amrConfig; rehash;
    diary(fullfile(out,stage+".log"));
    try
        runLocalPhase5(char(stage));
    catch ex
        fprintf(2,'%s\n',getReport(ex,'extended','hyperlinks','off'));
        diary off
        rethrow(ex);
    end
    diary off
end
cd(bundle);
project=fullfile(out,'MATLAB_AMR');
copyfile(fullfile(out,'*.log'),fullfile(project,'evidence'));
zip(fullfile(out,'MATLAB_AMR_Final.zip'),'MATLAB_AMR',out);
fprintf('Verified package: %s\n',fullfile(out,'MATLAB_AMR_Final.zip'));
end
function restore(folder,oldPath,oldEnv)
cd(folder); path(oldPath); setenv('AMR_RUN_DIR',oldEnv);
end
