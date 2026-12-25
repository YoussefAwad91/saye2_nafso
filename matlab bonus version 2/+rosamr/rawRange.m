function [ranges,geometry]=rawRange(pose,axleHeight,cfg,boxes)
s=cfg.robot.sensors.ultrasonic;
orientation=sensorRotation([0,0,pose(3)]);
origin=[pose(1:2),axleHeight]+[s.x,s.y,s.z]*orientation';
angles=linspace(-s.fov/2,s.fov/2,s.samples)';
directions=[cos(angles),sin(angles),zeros(size(angles))]*sensorRotation([s.roll,s.pitch,s.yaw])'*orientation';
ranges=inf(s.samples,1);
for k=1:size(boxes,1)
    if origin(1)<boxes(k,1)-s.max_range || origin(1)>boxes(k,2)+s.max_range || ...
            origin(2)<boxes(k,3)-s.max_range || origin(2)>boxes(k,4)+s.max_range, continue, end
    ranges=min(ranges,rayBoxDistance(origin,directions,boxes(k,:)));
end
ranges(ranges<s.min_range | ranges>s.max_range)=Inf;
ranges=double(single(ranges))';
if nargout>1, geometry=struct('origin',origin,'directions',directions); end
end
