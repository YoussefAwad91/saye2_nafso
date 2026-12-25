function testControl()
folder=fileparts(mfilename('fullpath'));
cfg=rosamr.config(2,'Clean',21,'filter','plain');
frames=jsondecode(fileread(fullfile(folder,'lane_oracle.json')));
for k=1:numel(frames)
    f=frames(k);
    lanes=rosamr.detectLanes(imread(fullfile(folder,f.file)),cfg.lane_detector_node);
    assert(max(abs(lanes-f.lanes),[],'all')<1e-9);
end
fprintf('PASS lane detector: %d reference RGB images\n',numel(frames));
curves=jsondecode(fileread(fullfile(folder,'trajectory_oracle.json')));
for row=curves'
    [a,b]=rosamr.trajectory(row(1),row(2),.32,cfg.lane_controller_node);
    assert(max(abs([a;b]-row(3:4)))<1e-12);
end
fprintf('PASS quintic avoidance: %d reference points\n',size(curves,1));
events=jsondecode(fileread(fullfile(folder,'control_oracle.json')));
controller=rosamr.LaneController(cfg.lane_controller_node);
mission=rosamr.Mission(cfg.mission_manager_node,2);
error=0;
for k=1:numel(events)
    e=events(k);
    odom=struct('stamp',e.now,'pose',e.pose','speed',e.speed,'omega',e.gyro);
    controller.odometry(e.now,odom); mission.odometry(odom);
    controller.picture(e.now,e.now,e.lanes); mission.picture(e.now,e.lanes);
    range=e.range;
    if ~isnumeric(range)
        if strcmp(range,'inf'), range=Inf; else, range=NaN; end
    end
    mission.obstacle(e.now,struct('distance',range,'minRange',.05,'maxRange',2),1.2);
    active=deliver(controller,mission);
    if e.advertise
        [stop,lane]=mission.publish(e.now);
        assert(stop==e.stop && lane==e.lane);
        controller.stop(e.now,stop);
        controller.target(e.now,lane);
    end
    active=[active,deliver(controller,mission)];
    cmd=controller.command(e.now);
    active=[active,deliver(controller,mission)]; %#ok<AGROW>
    assert(isequal(active(:),double(e.active(:))) && mission.completed==e.complete);
    error=max([error,abs(cmd-e.command'),abs(controller.trim.perMetre-e.trim)]);
end
assert(error<1e-11);
fprintf('PASS mission, LaneController, RoadFrame and TurnTrim: %d ticks; worst error %.3g\n',numel(events),error);
end

function active=deliver(c,m)
active=c.takeActiveEvents();
for value=active, m.active(value); end
end
