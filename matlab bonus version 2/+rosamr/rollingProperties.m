function model=rollingProperties(robot,parts,dt)
%ROLLINGPROPERTIES Reduce the pinned inertials to planar motion about the axle.
base=robot.base; wheel=robot.wheels; caster=robot.casters;
bracket=robot.bracket;
positions=[base.mass_x,0,base.mass_z; wheel.x_offset,wheel.track/2,0; ...
    wheel.x_offset,-wheel.track/2,0; caster.x_offset,0,caster.bottom_z+caster.radius; bracket.position(:)'];
mass=[base.mass;wheel.mass;wheel.mass;caster.mass;bracket.mass];
% The wheel cylinder's symmetry axis is axle y; yaw sees a transverse inertia.
yaw=[base.inertia(3);wheel.inertia(1);wheel.inertia(1);caster.inertia;bracket.inertia];
for k=1:numel(parts)
    part=parts(k);
    R=sensorRotation(part.rpy);
    q=part.inertia;
    I=[q.ixx,q.ixy,q.ixz;q.ixy,q.iyy,q.iyz;q.ixz,q.iyz,q.izz];
    positions(end+1,:)=part.position(:)'+part.com(:)'*R'; %#ok<AGROW>
    mass(end+1,1)=part.mass; %#ok<AGROW>
    yaw(end+1,1)=R(3,:)*I*R(3,:)'; %#ok<AGROW>
end
total=sum(mass);
centre=sum(positions.*mass,1)/total;
izAxle=sum(yaw + mass.*sum(positions(:,1:2).^2,2));
M=[total,-total*centre(2);-total*centre(2),izAxle];
A=[1,-wheel.track/2;1,wheel.track/2];
inverseMass=inv(M);
normalCaster=total*9.8*centre(1)/caster.x_offset;
normalWheel=(total*9.8-normalCaster)/2 + [1;-1]*total*9.8*centre(2)/wheel.track;
assert(all([normalWheel;normalCaster]>=0),'The centre of mass is outside the support triangle.');
model=struct('mass',total,'centre',centre,'yawInertiaAxle',izAxle, ...
    'wheelSpinInertia',wheel.inertia(3),'wheelNormalLoad',normalWheel, ...
    'casterNormalLoad',normalCaster,'M',M,'A',A,'massImpulse',inverseMass*A', ...
    'effectiveInverseMass',A*inverseMass*A','inverseMass',inverseMass, ...
    'maxImpulse',dt*wheel.friction*normalWheel);
end
