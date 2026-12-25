function model=cameraSetup(cfg)
s=cfg.robot.sensors.camera;
model.width=s.width; model.height=s.height;
model.focal=s.width/2/tan(s.hfov/2);
model.principal=([s.width,s.height]+1)/2;
model.mount=[s.x,s.y,s.z];
model.rotation=sensorRotation([s.roll,s.pitch,s.yaw])*[0,0,1;-1,0,0;0,-1,0];
model.clip=[s.near,s.far];
row=((1:s.height)'-model.principal(2))/model.focal;
axisLeft=[repmat((1-model.principal(1))/model.focal,s.height,1),row,ones(s.height,1)];
model.rayLeft=axisLeft*model.rotation';
model.rayStep=model.rotation(:,1)'/model.focal;
model.obstacles=reshape(cfg.world.obstacles,[],6);
model.scene=[model.obstacles, repmat([153,102,51],size(model.obstacles,1),1)];
model.background=[179,204,230];
model.texture=[];
if strcmp(cfg.floor,'corridor')
    root=fileparts(fileparts(mfilename('fullpath')));
    model.texture=imread(fullfile(root,'reference','src','gazebo','worlds','corridor','floor.jpg'));
    model.period=cfg.corridor.period;
    model.background=cfg.corridor.background;
    for i=1:numel(cfg.corridor.surfaces)
        surf=cfg.corridor.surfaces(i);
        model.scene(end+1,:)=[surf.bounds(:)',surf.rgb(:)'];
    end
end
end
