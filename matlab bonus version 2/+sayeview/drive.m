function result = drive(task,noise,seed,algorithm)
% This is the entire interface to the validated driving code.
% Use the same capture=true path as animateRos2Task.
root = fileparts(fileparts(mfilename('fullpath')));
for n = {'runRos2Task','rosamr.config','rosamr.run'}
    if ~startsWith(which(n{1}),[root filesep],'IgnoreCase',ispc)
        error('sayeview:Path','Set Current Folder to the folder containing launchTask1GUI.m. Check for an older copy on the path.');
    end
end
validateattributes(seed,{'double'},{'real','scalar','finite','integer','nonnegative','<=',flintmax});
rosamr.config(task,noise,seed,algorithm,'plain');
result = runRos2Task(task,noise,seed,algorithm,'plain',true);
end
