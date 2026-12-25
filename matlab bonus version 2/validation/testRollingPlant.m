function testRollingPlant()
c=rosamr.config(2,'Clean',21,'filter','plain');
c.plantModel='traction';
dt=c.world.step;
model=rosamr.rollingProperties(c.robot,c.parts,dt);
assert(abs(model.mass-(c.robot.base.mass+2*c.robot.wheels.mass+c.robot.casters.mass+ ...
    c.robot.bracket.mass+sum([c.parts.mass])))<1e-13);
assert(all(eig(model.M)>0) && model.wheelSpinInertia>0);
assert(abs(sum(model.wheelNormalLoad)+model.casterNormalLoad-9.8*model.mass)<1e-13);
for target={[.25;0],[0;1],[-.25;0]}
    [q,J]=rosamr.rollingStep([0;0],target{1},model,dt,true);
    assert(all(abs(J)<=model.maxImpulse+eps) && norm(q)>0 && norm(q)<norm(target{1}));
    assert(norm(model.M*q-model.A'*J)<1e-13);
end
[q,J]=rosamr.rollingStep([0;0],[.25;0],model,dt,false);
assert(all(q==0) && all(J==0));
plant=rosamr.Plant(c);
plant.rates=[3 3];
plant.advance();
assert(abs(plant.angles(1)-.003)<eps && all(plant.wheelTorque>0));
for k=2:100, plant.advance(); end
assert(plant.z==c.robot.wheels.radius && abs(plant.speed-3*c.robot.wheels.radius)<1e-14);
assert(plant.pose(1)<.15+.1*3*c.robot.wheels.radius && abs(plant.angles(1)-.3)<1e-12);
speed=plant.speed;
plant.rates=[0 0];
plant.advance();
assert(plant.speed<speed && plant.speed>0 && abs(plant.angles(1)-.3)<1e-12);
% After an abrupt differential target, turn rate settles to inverse kinematics.
turning=rosamr.Plant(c);
turning.rates=[2 4];
for k=1:100, turning.advance(); end
expected=c.robot.wheels.radius*2/c.robot.wheels.track;
assert(abs(turning.omega-expected)<1e-14 && turning.pose(3)>0 && turning.pose(3)<.1*expected);
assert(norm(turning.angles-[.2 .4],Inf)<1e-12);
plant.pose=[3.6,-.2,0];
plant.rates=[6 6];
for k=1:650, plant.advance(); end
assert(plant.contact && plant.speed==0 && plant.pose(1)>3.6 && plant.pose(1)<3.9);
stop=plant.pose;
plant.rates=[-6 -6];
for k=1:100, plant.advance(); end
assert(~plant.contact && plant.pose(1)<stop(1));
c=rosamr.config(2,'Clean',21,'filter','corridor');
c.plantModel='traction'; plant=rosamr.Plant(c);
plant.pose=[4,-.80,-pi/2]; plant.rates=[6 6];
for k=1:650, plant.advance(); end
assert(plant.contact && plant.pose(2)<-.80 && plant.pose(2)>-1.05);
fprintf('PASS source inertia and wheel load, bounded traction and yaw, shaft speed steps, box and wall contact (mass %.8f kg, axle yaw inertia %.8f kg m^2)\n',model.mass,model.yawInertiaAxle);
end
