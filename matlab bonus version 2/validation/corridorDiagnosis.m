function corridorDiagnosis(folder,phase)
% Compare saved runs and isolate the origins of the suspect sensor readings offline.
if nargin<2, phase='before'; end
for floor={'plain','corridor'}
    data=load(fullfile(folder,[phase,'_',floor{1},'.mat']),'r');
    run=data.r;
    c=rosamr.config(2,'Normal',21,'filter',floor{1});
    cam=rosamr.cameraSetup(c);
    boxes=cam.scene(:,1:6);
    fprintf('\n%s %s (%.1f wall s). t x y yaw | camera offset heading conf | road angle centre age | v w | range source\n',floor{1},phase,run.wallSeconds);
    for time=[25.5 26 26.35 26.5 26.6 27.5 30.5 34.85 36.3 36.4 40.6]
        [~,i]=min(abs(run.diagnostics.time-time));
        v=run.diagnostics(i,:);
        j=find(run.camera(:,1)<=v.time,1,'last');
        k=find(run.command(:,1)<=v.time,1,'last');
        p=[v.truthX,v.truthY,v.truthYaw];
        [~,beam]=rosamr.rawRange(p,v.axleHeight,c,boxes);
        distance=inf(size(boxes,1),1);
        for box=1:size(boxes,1)
            distance(box)=min(rayBoxDistance(beam.origin,beam.directions,boxes(box,:)));
        end
        [hit,index]=min(distance);
        source='out-of-range';
        if hit<=c.robot.sensors.ultrasonic.max_range
            if index<=size(cam.obstacles,1)
                source=sprintf('obstacle %d',index);
            else
                source=c.corridor.surfaces(index-size(cam.obstacles,1)).name;
            end
        end
        fprintf('%5.2f %6.3f %7.3f %7.3f | %7.3f %7.3f %.2f | %7.3f %7.3f %5.2f | %5.3f %7.3f | %5.3f %s\n', ...
            v.time,p,run.camera(j,3:5),v.roadAngle,v.roadCentre,v.time-v.roadSeen,run.command(k,2:3),hit,source);
        if strcmp(floor{1},'corridor') && time>=25.5 && time<=27.5
            % Sensor ablations at identical poses. These signals never drive the simulation.
            p=interp1(run.truth(:,1),run.truth(:,2:4),run.camera(j,1));
            baseline=cam;
            for layer={'full','no texture','no walls','plain material'}
                test=baseline;
                if ismember(layer{1},{'no texture','plain material'}), test.texture=[]; end
                if ismember(layer{1},{'no walls','plain material'}), test.scene=test.scene(1:size(test.obstacles,1),:); end
                image=rosamr.renderCamera(p,v.axleHeight,c.world,test);
                m=rosamr.detectLanes(image,c.lane_detector_node);
                fprintf('  %-14s current [%d %+6.3f %+6.3f %.2f], right [%d %+6.3f %+6.3f %.2f]\n',layer{1},m(1,:),m(3,:));
            end
        end
    end
    fprintf('Mission requests: %s; active transitions: %s\n',jsonencode(run.requests),jsonencode(run.maneuvers));
    fprintf('Peak actual speed %.5f m/s, peak yaw rate %.5f rad/s; RMS %.5f / %.5f\n', ...
        max(abs(run.truth(:,5))),max(abs(run.truth(:,6))),sqrt(mean(run.truth(:,5).^2)),sqrt(mean(run.truth(:,6).^2)));
end
end
