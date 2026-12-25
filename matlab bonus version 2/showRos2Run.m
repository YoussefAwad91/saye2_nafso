function fig=showRos2Run(run)
%SHOWROS2RUN CAD, camera and sensor timeline for a captured pinned-branch run.
assert(isfield(run,'frames') && ~isempty(run.frames), ...
    'Capture the original frames with runRos2Task(task,mode,seed,positionFrom,floor,true).');
c=rosamr.config(run.task,run.mode,run.seed,run.positionFrom,run.floor);
root=fileparts(mfilename('fullpath'));
fig=figure('Name',sprintf('4512981 | Task %d, %s, seed %d',run.task,run.mode,run.seed), ...
    'Color','white','Position',[75,75,1370,790]);
scene=viewport(fig,[.025 .477 .475 .489]); hold(scene,'on');
closeup=viewport(fig,[.511 .477 .220 .489]); hold(closeup,'on');
floorBounds=c.world.floor(:)';
floorBounds(5:6)=[-.10,0];
if strcmp(c.floor,'corridor')
    texture=imread(fullfile(root,'reference','src','gazebo','worlds','corridor','floor.jpg'));
    texture=repmat(texture(1:8:end,1:8:end,:),2,15);
    surface(scene,[floorBounds(1),floorBounds(2);floorBounds(1),floorBounds(2)], ...
        [floorBounds(3),floorBounds(3);floorBounds(4),floorBounds(4)],zeros(2),texture, ...
        'FaceColor','texturemap','EdgeColor','none');
    for i=1:numel(c.corridor.surfaces)
        part=c.corridor.surfaces(i);
        box(scene,part.bounds,part.rgb/255);
    end
else
    box(scene,floorBounds,c.world.floorRgb/255);
end
for tape=c.world.tape', box(scene,tape,[.025,.025,.028]); end
obstacles=reshape(c.world.obstacles,[],6);
for obstacle=obstacles', box(scene,obstacle,[.60,.37,.21]); end
line(scene,[10,10],[-.53,.53],[.002,.002],'Color',[.1,.6,.35],'LineWidth',2,'HandleVisibility','off');
truth=run.truth;
estimate=run.estimate;
truePath=plot3(scene,truth(:,2),truth(:,3),repmat(.012,size(truth,1),1),'-','Color',[0,.36,.64], ...
    'LineWidth',1.4,'DisplayName','Ground truth');
estimatePath=plot3(scene,estimate(:,2),estimate(:,3),repmat(.015,size(estimate,1),1),'--','Color',[.80,.27,.08], ...
    'LineWidth',1.4,'DisplayName',[run.positionFrom,' estimate']);
legend(scene,[truePath,estimatePath],'Location','northwest');
axis(scene,'equal'); axis(scene,'vis3d');
xlim(scene,[-.4,11.5]); ylim(scene,[-1.35,1.35]); zlim(scene,[-.02,1.3]);
camproj(scene,'perspective'); view(scene,[-28,53]); grid(scene,'on');
xlabel(scene,'World x (m)'); ylabel(scene,'World y (m)');
title(scene,'Course and localization');
scene.Interactions=[rotateInteraction,zoomInteraction];
axtoolbar(scene,{'rotate','zoomin','zoomout','restoreview'});
light(scene,'Position',[-2,-3,8],'Style','infinite');

model=hgtransform('Parent',scene,'Tag','CADRobot');
for i=1:numel(c.parts)
    part=c.parts(i);
    mesh=stlread(fullfile(root,'reference','src','description','meshes',part.mesh));
    rotation=sensorRotation(part.rpy);
    vertices=mesh.Points*rotation'+part.position(:)';
    patch('Parent',model,'Faces',mesh.ConnectivityList,'Vertices',vertices, ...
        'FaceColor',[.45,.56,.66],'EdgeColor','none','FaceLighting','gouraud','HandleVisibility','off');
end
wheels=gobjects(1,2);
for k=1:2
    wheels(k)=hgtransform('Parent',model,'Tag',sprintf('CADWheel%d',k));
    tire(wheels(k),c.robot.wheels.radius,c.robot.wheels.width);
end
[r,s,z]=sphere(16);
caster=c.robot.casters;
surface('Parent',model,'XData',caster.x_offset+caster.radius*r,'YData',caster.radius*s, ...
    'ZData',caster.bottom_z+caster.radius+caster.radius*z, ...
    'FaceColor',[.58,.60,.63],'EdgeColor','none','HandleVisibility','off');
replica=copyobj(model,closeup);
detailWheels=[findobj(replica,'Tag','CADWheel1'),findobj(replica,'Tag','CADWheel2')];
axis(closeup,'equal'); axis(closeup,'vis3d'); axis(closeup,'off');
view(closeup,[-30,25]); camproj(closeup,'perspective');
light(closeup,'Position',[3,-4,8],'Style','infinite');
title(closeup,'Robot CAD');
closeup.Interactions=[rotateInteraction,zoomInteraction];
hitLine=line(scene,NaN,NaN,NaN,'LineWidth',1.4,'Color',[.92,.38,.1],'HandleVisibility','off');
missLine=line(scene,NaN,NaN,NaN,'LineStyle',':','Color',[.14,.42,.55],'HandleVisibility','off');

video=viewport(fig,[.742 .477 .234 .489]);
frame=image(video,run.frames{1}); axis(video,'image'); axis(video,'off');
frameTitle=title(video,'RGB camera');
tof=viewport(fig,[.025 .080 .305 .376]);hold(tof,'on');
plot(tof,run.range(:,1),run.range(:,2),'.','Color',[.22,.46,.69]);
missing=isnan(run.range(:,2));
plot(tof,run.range(missing,1),zeros(nnz(missing),1),'rx');
yline(tof,c.obstacle_detector_node.detection_range_m,'--');
ylabel(tof,'ToF (m)'); xlabel(tof,'Source time (s)'); title(tof,'VL53L0X output; red = invalid');
gyro=viewport(fig,[.346 .080 .305 .376]);hold(gyro,'on');
plot(gyro,run.imu(:,1),run.imu(:,2),'Color',[.29,.49,.72]);
plot(gyro,truth(:,1),truth(:,6),'Color',[.82,.30,.11]);
legend(gyro,'IMU measurement','Plant yaw rate','Location','best');
ylabel(gyro,'rad/s'); xlabel(gyro,'Source time (s)'); title(gyro,'Gyroscope');
encoders=viewport(fig,[.667 .080 .309 .376]);hold(encoders,'on');
plot(encoders,run.wheel(:,1),run.wheel(:,2:3));
ylabel(encoders,'rad/s'); xlabel(encoders,'Source time (s)'); title(encoders,'Encoder rates');
legend(encoders,'Left','Right','Location','best');
marks=[xline(tof,0,'HandleVisibility','off'),xline(gyro,0,'HandleVisibility','off'),xline(encoders,0,'HandleVisibility','off')];
duration=max(.001,truth(end,1));
seek=uicontrol(fig,'Style','slider','Units','normalized','Position',[.025,.023,.64,.027], ...
    'Min',0,'Max',duration,'Value',0,'Callback',@drawSample);
status=uicontrol(fig,'Style','text','Units','normalized','Position',[.68,.018,.30,.036], ...
    'BackgroundColor','white','HorizontalAlignment','left');
play=uicontrol(fig,'Style','togglebutton','String','Play','Units','normalized', ...
    'Position',[.025,.019,.061,.034],'Callback',@togglePlay);
seek.Position=[.098,.023,.566,.027];
player=timer('ExecutionMode','fixedSpacing','Period',.04,'TimerFcn',@advance);
fig.DeleteFcn=@closePlayer;
anchor=[];
drawSample(seek,[]);

    function togglePlay(~,~)
        if play.Value
            if seek.Value>=duration, seek.Value=0; end
            play.String='Pause'; anchor=tic;
            if strcmp(player.Running,'off'), start(player); end
        else
            stop(player); play.String='Play';
        end
    end

    function advance(~,~)
        seek.Value=min(duration,seek.Value+toc(anchor));
        anchor=tic;
        drawSample(seek,[]);
        if seek.Value>=duration, play.Value=0; togglePlay([],[]); end
    end

    function closePlayer(~,~)
        if isvalid(player), stop(player); delete(player); end
    end

    function drawSample(source,~)
        t=source.Value;
        k=find(truth(:,1)<=t,1,'last');
        pose=truth(k,2:4);
        model.Matrix=makehgtform('translate',[pose(1:2),c.robot.wheels.radius]) ...
            *makehgtform('zrotate',pose(3));
        for j=1:2
            wheels(j).Matrix=makehgtform('translate',[0,(3-2*j)*c.robot.wheels.track/2,0]) ...
                *makehgtform('yrotate',truth(k,6+j));
            detailWheels(j).Matrix=wheels(j).Matrix;
        end
        k=find(run.camera(:,1)<=t,1,'last');
        frame.CData=run.frames{k};
        frameTitle.String=sprintf('RGB camera | %.3f s',run.camera(k,1));
        q=find(run.range(:,1)<=t,1,'last');
        z=run.beams{q};
        valid=isfinite(z.rays);
        mn=run.range(q,3); mx=run.range(q,4);
        shown=valid & z.rays>=mn & z.rays<=mx;
        rays(hitLine,z.beam.origin,z.beam.directions(shown,:).*z.rays(shown)');
        rays(missLine,z.beam.origin,z.beam.directions(~shown,:)*mx);
        status.String=sprintf('%.2f s | ToF %.3g m | yaw %.3f rad',t,run.range(q,2),pose(3));
        for m=marks, m.Value=t; end
    end
end

function ax=viewport(fig,position)
panel=uipanel(fig,'Units','normalized','Position',position,'BorderType','line', ...
    'HighlightColor',[.81 .85 .88],'BackgroundColor','white');
ax=axes(panel,'Units','normalized','Position',[.15 .16 .81 .73], ...
    'ClippingStyle','rectangle','Color','white','FontSize',9);
end

function box(ax,b,color)
x=b(1:2);y=b(3:4);z=b(5:6);
xyz=[x(1) y(1) z(1);x(2) y(1) z(1);x(2) y(2) z(1);x(1) y(2) z(1); ...
     x(1) y(1) z(2);x(2) y(1) z(2);x(2) y(2) z(2);x(1) y(2) z(2)];
patch(ax,'Vertices',xyz,'Faces',[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8], ...
    'FaceColor',color,'EdgeColor','none','HandleVisibility','off');
end

function tire(parent,r,width)
[a,b,z]=cylinder(r,32);
surface('Parent',parent,'XData',a,'YData',width*(z-.5),'ZData',b, ...
    'FaceColor',[.15,.16,.18],'EdgeColor','none','HandleVisibility','off');
for side=[-1,1]
    patch('Parent',parent,'XData',a(1,:),'YData',side*width/2*ones(size(a(1,:))), ...
        'ZData',b(1,:),'FaceColor',[.22,.24,.26],'EdgeColor','none','HandleVisibility','off');
end
end

function rays(handle,origin,vectors)
n=size(vectors,1);
xyz=reshape([repmat(origin,n,1),origin+vectors,nan(n,3)]',3,[])';
set(handle,'XData',xyz(:,1),'YData',xyz(:,2),'ZData',xyz(:,3));
end
