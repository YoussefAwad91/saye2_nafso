function c=config(task,mode,seed,positionFrom,floor)
arguments
    task (1,1) double {mustBeMember(task,[1 2])}
    mode (1,:) char {mustBeMember(mode,{'Clean','Normal','New noise','Harsh'})}
    seed (1,1) double {mustBeInteger,mustBeNonnegative}
    positionFrom (1,:) char {mustBeMember(positionFrom,{'filter','wheels'})}
    floor (1,:) char {mustBeMember(floor,{'plain','corridor'})}
end
persistent source
if isempty(source)
    root=fileparts(fileparts(mfilename('fullpath')));
    source=jsondecode(fileread(fullfile(root,'assets','referenceConfig.json')));
end
c=source.sim;
c.world=source.worlds(task);
c.world.spawn=c.world.spawn(:)';
c.world.floor=c.world.floor(:)';
c.robot=source.robot;
c.parts=source.parts;
c.corridor=source.corridor;
c.localizer=c.localization_node;
c.localizer.initial=c.world.spawn;
c.localizer.encoder_cpr=c.sensor_noise_adapter.encoder_cpr;
c.localizer.position_from=positionFrom;
c.noise=c.sensor_noise_adapter;
fields=fieldnames(c.ultrasonic_sim_adapter);
for k=1:numel(fields), c.noise.(fields{k})=c.ultrasonic_sim_adapter.(fields{k}); end
c.task=task; c.mode=mode; c.seed=seed; c.floor=floor;
if strcmp(floor,'corridor')
    c.world.floor=source.corridor.floor(:)';
    c.lane_detector_node.black_threshold=source.corridor.lane.black_threshold;
    c.lane_detector_node.max_relative_brightness=source.corridor.lane.max_relative_brightness;
end
end
