function result=run(c,capture,timeout)
% Deterministic event delivery on the SDF's millisecond physics clock.
dt=c.world.step; ticks=round(timeout/dt);
plant=rosamr.Plant(c);
noise=rosamr.SensorNoise(c.noise,c.mode,c.seed);
localization=rosamr.Localization(c.localizer);
mission=rosamr.Mission(c.mission_manager_node,2*(c.task==2));
controller=rosamr.LaneController(c.lane_controller_node);
drive=rosamr.DriveCommands(c.diff_drive_controller_node);
harsh=strcmp(c.mode,'Harsh');
if harsh, transport=rosamr.HarshTransport(c.seed); end
newNoise=strcmp(c.mode,'New noise');
camera=rosamr.cameraSetup(c);
if newNoise, errors=rosamr.PictureErrors(c.seed,camera.width,camera.height,1); end
camEvery=c.robot.sensors.camera.update_rate;
truthEvery=round(1/(50*dt)); wheelEvery=round(.02/dt);
imuEvery=round(1/(c.robot.sensors.imu.update_rate*dt));
rangeEvery=round(1/(c.robot.sensors.ultrasonic.update_rate*dt));
estimateEvery=round(1/(c.localizer.update_rate_hz*dt));
controlEvery=round(1/(c.lane_controller_node.control_rate_hz*dt));
missionEvery=round(1/(c.mission_manager_node.publish_rate_hz*dt));
baseLidar=reshape(c.world.obstacles,[],6);
if strcmp(c.floor,'corridor'), baseLidar=camera.scene(:,1:6); end
tf=zeros(floor(ticks/truthEvery)+1,8); est=NaN(floor(ticks/estimateEvery)+1,9);
imuTrace=NaN(floor(ticks/imuEvery)+1,4); wheels=NaN(floor(ticks/wheelEvery)+1,5);
range=NaN(floor(ticks/rangeEvery)+1,4);
cameraLog=zeros(ceil(timeout*camEvery)+2,13);
commands=NaN(floor(ticks/controlEvery)+1,5);
modeEvents=zeros(0,2); advertisements=zeros(0,4);
finishStamp=NaN; camN=0; sentN=0; estimateN=0; wheelN=0; imuN=0; rangeN=0; truthN=0;
hit=false; previousPose=[NaN NaN NaN NaN]; raw=[]; lastLanes=[];
frames={}; geometry={};
logDiagnostics=isfield(c,'diagnostics') && c.diagnostics;
if logDiagnostics
    names={'time','roadAngle','roadCentre','roadSeen','trim','laneAge','rangeAge','odomAge', ...
        'stopAge','waiting','obstacleActive','handled','clear','laneActive','missionStop', ...
        'controllerFailed','rawRange','truthX','truthY','truthYaw','axleHeight'};
    diagnostics=NaN(size(commands,1),numel(names));
end
for tick=0:ticks
    now=tick*1e6*1e-9; % seconds from integer nanoseconds
    if mod(tick,wheelEvery)==0
        [rates,angles]=noise.wheels(now,plant.angles,plant.rates);
        if ~isempty(rates)
            localization.enqueue(now,now,1,rates);
            wheelN=wheelN+1; wheels(wheelN,:)=[now,rates,angles];
        end
    end
    if mod(tick,imuEvery)==0
        reading=noise.imu(now,plant.omega,plant.accelX);
        if ~isempty(reading)
            localization.enqueue(now,now,2,[reading.rate,reading.variance,0]); % orientation invalid, gyro covariance valid
            imuN=imuN+1; imuTrace(imuN,:)=[now,reading.rate,reading.variance,reading.accelX];
        end
    end
    if tick*camEvery>=camN/dt-1e-9
        camN=camN+1;
        if ~harsh || transport.image(now)
            p=[plant.pose,plant.z]; moved=~isequal(p,previousPose);
            if moved
                raw=rosamr.renderCamera(plant.pose,plant.z,c.world,camera);
                previousPose=p;
            end
            if newNoise
                image=errors.apply(raw,now);
                lanes=rosamr.detectLanes(image,c.lane_detector_node);
            else
                image=raw;
                if moved || isempty(lastLanes), lastLanes=rosamr.detectLanes(raw,c.lane_detector_node); end
                lanes=lastLanes;
            end
            controller.picture(now,now,lanes); mission.picture(now,lanes);
            sentN=sentN+1; cameraLog(sentN,:)=[now,reshape(lanes',1,[])];
            if capture, frames{sentN,1}=image; end %#ok<AGROW>
        end
    end
    if mod(tick,rangeEvery)==0
        [rays,beam]=rosamr.rawRange(plant.pose,plant.z,c,baseLidar);
        z=c.robot.sensors.ultrasonic;
        reading=noise.scan(rays,double(single(z.min_range)),double(single(z.max_range)));
        reading.distance=double(single(reading.distance));
        reading.maxRange=double(single(reading.maxRange));
        mission.obstacle(now,reading,c.obstacle_detector_node.detection_range_m);
        rangeN=rangeN+1; range(rangeN,:)=[now,reading.distance,reading.minRange,reading.maxRange];
        if capture, geometry{rangeN,1}=struct('beam',beam,'rays',rays); end %#ok<AGROW>
    end
    if tick>0 && mod(tick,estimateEvery)==0
        odom=localization.publish(now);
        if ~isempty(odom)
            drive.odometry(odom); controller.odometry(now,odom); mission.odometry(odom);
            estimateN=estimateN+1;
            est(estimateN,:)=[odom.stamp,odom.pose,odom.speed,odom.omega, ...
                odom.P(1,1),odom.P(1,2),odom.P(2,2)];
        end
    end
    modeEvents=activeEvents(controller,mission,now,modeEvents);
    if tick>0 && mod(tick,missionEvery)==0
        [stop,lane]=mission.publish(now);
        advertisements(end+1,:)=[now,lane,stop,mission.finished]; %#ok<AGROW>
        controller.stop(now,stop);
        if harsh
            output=transport.stop(now,stop);
            if ~isempty(output), plant.rates=output; end
        end
        controller.target(now,lane);
        if mission.finished && isnan(finishStamp), finishStamp=now; end
    end
    if tick>0 && mod(tick,controlEvery)==0
        if logDiagnostics
            diagnostics(round(tick/controlEvery),:)=[now,controller.road.angle, ...
                controller.road.centre,controller.road.seen,controller.trim.perMetre, ...
                now-mission.laneStamp,now-mission.validRangeStamp,now-mission.odomStamp, ...
                now-controller.stopStamp,mission.waiting,mission.obstacleActive,mission.handled, ...
                mission.clear,mission.laneActive,controller.stopped,controller.failed, ...
                min(rays),plant.pose,plant.z];
        end
        body=controller.command(now);
        rates=drive.command(now,[body(1),0,body(2)]);
        commands(round(tick/controlEvery),:)=[now,body,rates];
        if harsh
            rates=transport.command(now,now,rates);
        end
        if ~isempty(rates), plant.rates=rates; end
    end
    if tick>0 && mod(tick,100)==0
        z=drive.watchdog(now);
        if ~isempty(z)
            if harsh, z=transport.command(now,now,z); end
            if ~isempty(z), plant.rates=z; end
        end
    end
    if harsh && tick>0 && mod(tick,10)==0
        rates=transport.drain(now);
        if ~isempty(rates), plant.rates=rates(end,:); end
    end
    modeEvents=activeEvents(controller,mission,now,modeEvents);
    if mod(tick,truthEvery)==0
        truthN=truthN+1;
        tf(truthN,:)=[now,plant.pose,plant.speed,plant.omega,plant.angles];
    end
    if now-finishStamp>=1, break, end
    plant.advance();
    hit=hit || plant.contact;
end
result=struct('task',c.task,'mode',c.mode,'seed',c.seed,'positionFrom',c.localizer.position_from, ...
    'floor',c.floor,'truth',tf(1:truthN,:),'estimate',est(1:estimateN,:), ...
    'wheel',wheels(1:wheelN,:),'imu',imuTrace(1:imuN,:),'range',range(1:rangeN,:), ...
    'camera',cameraLog(1:sentN,:),'command',commands(isfinite(commands(:,1)),:), ...
    'maneuvers',modeEvents,'mission',advertisements,'requests',mission.transitions, ...
    'finished',mission.finished,'finishMessageTime',finishStamp,'stopTime',now, ...
    'failed',controller.failed,'plantContact',hit,'wheelCommandFinal',plant.rates);
if capture, result.frames=frames; result.beams=geometry; end
if logDiagnostics
    result.diagnostics=array2table(diagnostics(isfinite(diagnostics(:,1)),:),'VariableNames',names);
end
result.metrics=rosamr.score(result,c);
end

function log=activeEvents(controller,mission,t,log)
for event=controller.takeActiveEvents()
    mission.active(event);
    log(end+1,:)=[t,event]; %#ok<AGROW>
end
end
