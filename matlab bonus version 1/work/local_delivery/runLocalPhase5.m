function runLocalPhase5(stage)
%RUNLOCALPHASE5 Run one verification stage in the selected local run folder.
bundle=fileparts(mfilename('fullpath'));
out=getenv('AMR_RUN_DIR');
assert(isfolder(out),'Launch RUN_LOCAL.cmd to create a fresh run directory.');
project=fullfile(out,'MATLAB_AMR');
original=fullfile(out,'original','MATLAB_AMR');
evidence=fullfile(project,'evidence');
fprintf('Stage %s | MATLAB %s | %s\n',stage,version,computer);
switch stage
    case 'baseline'
        unzip(fullfile(bundle,'Phase45.zip'),fileparts(original));
        cd(original);
        fprintf('Original project: %s\n',pwd);
        cfg=amrConfig();
        assert(abs(cfg.control.finishDistance-9.85)<1e-12 && isfile('phase4_5_test_results.txt'));
        assert(cfg.control.cruiseSpeed==0.25 && cfg.avoidance.speed==0.22);
        a=runTask1(); b=runTask2();
        disp(a.metrics); disp(b.metrics);
        addpath(fullfile(bundle,'updates'),'-end');
        requirePass(a,cfg); requirePass(b,cfg);
        assert(abs(a.metrics.completionTime-39.8875)<=0.0001 && abs(b.metrics.completionTime-43.4285)<=0.0001,'Baseline crossing times differ.');
        assert(abs(b.metrics.minObstacleClearance-0.129081)<=1e-6 && abs(b.metrics.laneKeepingRMSE-0.001675)<=1e-6,'Baseline geometry differs.');
        assert(abs(b.metrics.positionRMSE-0.000229)<=1e-6 && abs(b.metrics.maxPositionError-0.000300)<=1e-6);
        assert(max(abs(b.trace.pose(b.trace.request,1)-[2.212;6.220]))<0.001);
        save(fullfile(out,'matched_baseline.mat'),'a','b');
        fprintf('Reproduced corrected baseline.\n');
    case 'select'
        baseline=load(fullfile(out,'matched_baseline.mat'));
        copyfile(original,project);
        copyfile(fullfile(bundle,'updates','*.m'),project);
        if ~isfolder(evidence), mkdir(evidence); end
        cd(project);
        originalConfig=fileread('amrConfig.m');
        cfg=amrConfig();
        speeds=[cfg.control.cruiseSpeed,cfg.avoidance.speed; 0.30,0.22; 0.30,0.25];
        for i=1:size(speeds,1)
            cfg.control.cruiseSpeed=speeds(i,1);
            cfg.avoidance.speed=speeds(i,2);
            if i==1
                a=baseline.a; b=baseline.b;
                rows=trialRow(0,cfg,a,b);
            else
                a=scenario(1,cfg); b=scenario(2,cfg);
                rows(i)=trialRow(i-1,cfg,a,b);
            end
            save(fullfile(evidence,sprintf('trial_%d_metrics.mat',i-1)),'a','b','cfg');
            writetable(struct2table(rows),fullfile(evidence,'speed_trials.csv'));
            disp(struct2table(rows(i)));
            if i==2 && ~rows(i).NominalPass, break; end
        end
        eligible=find([rows.NominalPass]);
        [~,order]=sort([rows(eligible).Combined_s]);
        chosen=[];
        for idx=reshape(eligible(order),1,[])
            cfg.control.cruiseSpeed=rows(idx).Cruise_mps;
            cfg.avoidance.speed=rows(idx).Avoidance_mps;
            b=scenario(2,cfg);
            failures=robustness(cfg,b);
            if isempty(failures)
                chosen=idx; rows(idx).Robustness="Passed";
            else
                rows(idx).Robustness="Failed: "+strjoin(failures,", ");
            end
            writetable(struct2table(rows),fullfile(evidence,'speed_trials.csv'));
            if ~isempty(chosen), break; end
        end
        assert(~isempty(chosen),'All eligible settings failed robustness. See speed_trials.csv.');
        rows(chosen).Selected=true;
        picked=rows(chosen);
        writetable(struct2table(rows),fullfile(evidence,'speed_trials.csv'));
        setSpeedConfig(originalConfig,picked);
        improvement=100*(rows(1).Combined_s-picked.Combined_s)/rows(1).Combined_s;
        fprintf('Selected trial %d | combined %.4f s | %.3f percent reduction\n',picked.Trial,picked.Combined_s,improvement);
        save(fullfile(evidence,'selection.mat'),'picked','improvement');
        copyfile(fullfile(bundle,'Phase45.zip'),fullfile(evidence,'original_phase45.zip'));
    case 'regression'
        cd(project); cfg=amrConfig();
        s=load(fullfile(evidence,'selection.mat'));
        assert(cfg.control.cruiseSpeed==s.picked.Cruise_mps && cfg.avoidance.speed==s.picked.Avoidance_mps);
        runPhase1Tests; runPhase2Tests;
        p3=runPhase3Tests(); p4=runPhase4Tests();
        task1=p3.centered; task2=p4.nominal;
        requirePass(task1,cfg); requirePass(task2,cfg); requirePass(p4.shifted,cfg);
        assert(abs(task1.metrics.completionTime-s.picked.Task1_s)<1e-10 && abs(task2.metrics.completionTime-s.picked.Task2_s)<1e-10);
        file=fullfile(evidence,'selected_nominal.mat'); save(file,'task1','task2');
        runVisualizationTests(file,true);
        fprintf('All 31 regression groups and both integrated viewers passed.\n');
    case 'portable'
        isolated=tempname; copyfile(project,isolated);
        restoredefaultpath; cd(isolated); rehash;
        fprintf('Standalone location: %s\n',pwd);
        entries={'runTask1.m','runTask2.m','animateTask1.m','animateTask2.m','runVisualizationTests.m'};
        [deps,products]=matlab.codetools.requiredFilesAndProducts(entries);
        disp({products.Name}); assert(isequal({products.Name},{'MATLAB'}));
        own=startsWith(deps,[isolated filesep],'IgnoreCase',ispc);
        builtin=startsWith(deps,[matlabroot filesep],'IgnoreCase',ispc);
        assert(all(own|builtin),'Nonlocal project dependency detected.');
        assert(strcmpi(which('runTask1'),fullfile(isolated,'runTask1.m')));
        expected=load(fullfile(isolated,'evidence','selected_nominal.mat'));
        assert(isequaln(runTask1(),expected.task1) && isequaln(runTask2(),expected.task2),'Clean-copy outputs differ.');
        s=load(fullfile(evidence,'selection.mat'));
        writeReport(project,s,expected,isolated);
        fprintf('Standalone numerical verification passed.\n');
    otherwise
        error('Unknown stage %s',stage);
end
end

function r=scenario(task,cfg,world)
if nargin<3, world=makeWorld(task,cfg); end
r=simulateLaneTask(world,cfg,false);
if task==1
    [r.metrics,r.score]=scoreTask1(r.trace,world,cfg,r.controller);
else
    [r.metrics,r.score]=scoreTask2(r,cfg);
end
end

function requirePass(r,cfg)
[ok,fail]=phase5Checks(r,cfg);
assert(ok,'Run failed: %s',char(strjoin(fail,', ')));
end

function row=trialRow(num,cfg,a,b)
[pa,fa]=phase5Checks(a,cfg); [pb,fb]=phase5Checks(b,cfg);
x=a.metrics; y=b.metrics;
row=struct('Trial',num,'Cruise_mps',cfg.control.cruiseSpeed,'Avoidance_mps',cfg.avoidance.speed, ...
    'Task1_s',x.completionTime,'Task2_s',y.completionTime,'Combined_s',x.completionTime+y.completionTime, ...
    'Stop1_s',x.elapsedTime,'Stop2_s',y.elapsedTime,'Clearance_m',y.minObstacleClearance, ...
    'Lane1_RMSE_m',x.lateralRMSE,'Lane2_RMSE_m',y.laneKeepingRMSE,'Heading1_RMSE_rad',x.headingRMSE, ...
    'Heading2_Settled_RMSE_rad',sqrt(mean(b.trace.pose(~b.trace.changeActive,3).^2)), ...
    'XY1_RMSE_m',x.positionRMSE,'XY2_RMSE_m',y.positionRMSE,'XY2_max_m',y.maxPositionError, ...
    'PeakYaw1',x.maxAngularSpeed,'PeakYaw2',y.maxAngularSpeed,'PeakAccel1',x.maxAngularAcceleration,'PeakAccel2',y.maxAngularAcceleration, ...
    'Collisions1',x.collisionCount,'Collisions2',y.collisions,'Tape1',x.tapeContactCount,'OuterTape2',y.outerTapeContacts, ...
    'UnauthorizedDividerSamples2',y.dividerContactSamplesOutsideChange,'DividerEvents2',y.dividerTapeContacts,'Crossings2',y.dividerCrossings, ...
    'Boundary1',x.outerViolationCount,'Boundary2',y.outerViolations,'FinishRight',y.finishInRightLane, ...
    'NominalPass',pa && pb,'Reasons',strjoin([fa;fb],', '),'Robustness',"Not tested",'Selected',false);
end

function failures=robustness(cfg,nominal)
w=makeWorld(1,cfg); w.spawn(2)=w.spawn(2)+0.05;
r=scenario(1,cfg,w);
[~,failures]=phase5Checks(r,cfg);
if ~isequal(r.trace.estimate(1,:),[0 0 0]) || r.metrics.maxLateralError>0.051
    failures(end+1,1)="unknown offset";
end
shift=cfg; shift.task(2).obstacleCenters(:,1)=shift.task(2).obstacleCenters(:,1)+[0.35;-0.35];
r=scenario(2,shift); [~,shiftFail]=phase5Checks(r,shift); failures=[failures;shiftFail];
dx=r.trace.pose(r.trace.request,1); ref=nominal.trace.pose(nominal.trace.request,1);
if numel(dx)~=2 || dx(1)-ref(1)<=0.25 || ref(2)-dx(2)<=0.25
    failures(end+1,1)="relocated trigger displacement";
end
clearCfg=cfg; clearCfg.task(2).obstacleCenters=zeros(0,3); r=scenario(2,clearCfg);
m=r.metrics;
if ~(r.score.finished && strcmp(m.stopReason,'finished') && m.finishInRightLane && isinf(m.minObstacleClearance) && ...
        m.switches==0 && m.dividerTapeContacts==0 && m.outerTapeContacts==0 && m.outerViolations==0)
    failures(end+1,1)="clear road"; end
blocked=cfg; blocked.control.timeout=12; w=makeWorld(2,blocked); w.tape(3,1:2)=[12 13];
r=scenario(2,blocked,w); k=find(r.trace.blocked,1);
if isempty(k) || ~r.trace.detected(k) || any(r.trace.velocity(k:end,1)~=0) || any(r.trace.request) || ...
        r.metrics.collisions~=0 || r.metrics.outerViolations~=0 || r.score.finished || ~strcmp(r.metrics.stopReason,'timeout')
    failures(end+1,1)="unavailable adjacent lane"; end
end

function setSpeedConfig(source,picked)
old={'cfg.control.cruiseSpeed = 0.25;','cfg.avoidance.speed = 0.22;'};
new={sprintf('cfg.control.cruiseSpeed = %.2f;',picked.Cruise_mps),sprintf('cfg.avoidance.speed = %.2f;',picked.Avoidance_mps)};
for i=1:2
    assert(count(source,old{i})==1,'Unexpected configuration layout.');
    source=strrep(source,old{i},new{i});
end
f=fopen('amrConfig.m','w','n','UTF-8'); assert(f>=0); closeFile=onCleanup(@() fclose(f));
fprintf(f,'%s',source);
end

function writeReport(project,s,data,isolated)
a=data.task1.metrics; b=data.task2.metrics;
f=fopen(fullfile(project,'Phase5_Report.md'),'w','n','UTF-8'); assert(f>=0);
done=onCleanup(@() fclose(f));
fprintf(f,'# MATLAB AMR verification\n\nLocal MATLAB %s (%s). All 31 phase groups, two integrated playback checks and the clean-copy comparison passed.\n\n',version,computer);
fprintf(f,'| Requirement | Source / check | Result |\n|---|---|---|\n');
fprintf(f,'| Rear-wheel geometry and width | robotGeometry, runPhase1Tests | PASS, 0.180 m |\n');
fprintf(f,'| Both roads and four sensors | makeWorld, sampleSensors, runPhase1Tests, runPhase2Tests | PASS |\n');
fprintf(f,'| Lane perception, odometry and control | detectLanes, updateOdometry, task1Controller, runPhase3Tests | PASS, Task 1 crossing %.4f s and stop %.3f s |\n',a.completionTime,a.elapsedTime);
fprintf(f,'| Sensor-triggered obstacle avoidance | updateTask2Mission, task2Controller, runPhase4Tests | PASS, Task 2 crossing %.4f s and stop %.3f s |\n',b.completionTime,b.elapsedTime);
fprintf(f,'| Footprint and lane integrity | evaluateRun, scoreTask2 | PASS, %.6f m gap, %d divider contacts, %d unauthorized samples, right lane at crossing and rest |\n',b.minObstacleClearance,b.dividerTapeContacts,b.dividerContactSamplesOutsideChange);
fprintf(f,'| Motion and tracking | runPhase3Tests, runPhase4Tests | PASS, settled Task 2 lateral RMSE %.6f m, max yaw %.4f rad/s, max yaw acceleration %.4f rad/s^2 |\n',b.laneKeepingRMSE,b.maxAngularSpeed,b.maxAngularAcceleration);
fprintf(f,'| Trace, overlays, paths and playback | runVisualizationTests | PASS, recording enabled and disabled match exactly |\n');
fprintf(f,'| Standalone copy | Clean MATLAB path and comparison of both runs | PASS in %s |\n\n',isolated);
fprintf(f,'Selected %.2f m/s cruise and %.2f m/s avoidance. Combined time %.4f s. Improvement over the reproduced baseline %.3f percent. See evidence/speed_trials.csv for all trials and rejection reasons.\n\n',s.picked.Cruise_mps,s.picked.Avoidance_mps,s.picked.Combined_s,s.improvement);
fprintf(f,'Verdict: PASS WITH DOCUMENTED LIMITATIONS on the release printed above. Simulation uses ideal sensors and wheel actuation. Contacts are checked every 10 ms. Divider authorization is a modeling convention. Physical runs and ranking are outside this MATLAB assessment.\n');
clear done
if contains(fileread(fullfile(project,'README.md')),'## Phase 5 local results'), return; end
f=fopen(fullfile(project,'README.md'),'a','n','UTF-8'); assert(f>=0); done=onCleanup(@() fclose(f));
fprintf(f,'\n## Phase 5 local results\n\nRun `animateTask1` or `animateTask2` for a complete one-run demonstration. Run `a=runTask1()` or `b=runTask2()` for numeric outputs.\n');
fprintf(f,'Selected speeds %.2f and %.2f m/s. Combined crossing time %.4f s. See Phase5_Report.md, evidence/speed_trials.csv and the transcripts. The original baseline archive is evidence/original_phase45.zip.\n',s.picked.Cruise_mps,s.picked.Avoidance_mps,s.picked.Combined_s);
end
