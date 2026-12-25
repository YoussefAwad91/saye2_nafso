function runRos2Matrix(seeds,tasks,modes,floors,outputFolder,plantModel)
%RUNROS2MATRIX Run/resume the official five-seed plain-floor matrix by default.
arguments
    seeds (1,:) double = 21:25
    tasks (1,:) double = 1:2
    modes (1,:) cell = {'Clean','Normal','New noise','Harsh'}
    floors (1,:) cell = {'plain'}
    outputFolder (1,:) char = 'improvement/runs'
    plantModel (1,:) char {mustBeMember(plantModel,{'traction','kinematic'})} = 'traction'
end
folder=fullfile(fileparts(mfilename('fullpath')),'validation',outputFolder);
if ~isfolder(folder), mkdir(folder); end
for floor=floors
    for seed=seeds
        for mode=modes
            for task=tasks
                for position={'filter','wheels'}
                    c=mode{1}; loc=position{1}; surface=floor{1};
                    name=sprintf('task%d_%s_%d_%s_%s',task,strrep(c,' ','_'),seed,loc,surface);
                    file=fullfile(folder,[name,'.mat']);
                    if isfile(file), continue, end
                    watch=tic;
                    try
                        run=runRos2Task(task,c,seed,loc,surface,false,120,plantModel);
                        row=struct('task',task,'noise',c,'seed',seed,'positionFrom',loc,'floor',surface);
                        metrics=run.metrics;
                        keys=fieldnames(metrics);
                        for k=1:numel(keys), row.(keys{k})=metrics.(keys{k}); end
                        row.targetTransitions=jsonencode(run.requests);
                        row.activeTransitions=jsonencode(run.maneuvers);
                        mission=run.mission;
                        select=[true;any(diff(mission(:,2:4),1,1)~=0,2)];
                        row.missionTransitions=jsonencode(mission(select,:));
                        row.wallSeconds=toc(watch);
                        tmp=[tempname(folder),'.mat'];
                        save(tmp,'row');
                        movefile(tmp,file);
                        fprintf('%s %d %.3f s stop x %.4f m (wall %.1f s) %s\n',name,row.passed,row.stopTime_s,row.stopX_m,row.wallSeconds,row.reason);
                    catch exception
                        fprintf(2,'%s runtime error: %s\n',name,getReport(exception,'extended','hyperlinks','off'));
                    end
                end
            end
        end
    end
end
end
