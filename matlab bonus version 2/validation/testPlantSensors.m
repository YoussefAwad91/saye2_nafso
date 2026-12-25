function testPlantSensors()
c=rosamr.config(2,'Clean',21,'filter','plain');
assert(c.world.step==.001 && c.robot.wheels.radius==.0425 && c.robot.wheels.track==.183);
assert(c.robot.sensors.ultrasonic.samples==11 && c.robot.sensors.camera.update_rate==30);
assert(isequal(c.world.tape(:,1:2),repmat([0 12],3,1)));
pose=[2.5,-.2,0];
rays=rosamr.rawRange(pose,c.robot.wheels.radius,c,c.world.obstacles);
known=3.9-(pose(1)+c.robot.sensors.ultrasonic.x);
assert(numel(rays)==11 && abs(rays(6)-known)<1e-7 && min(rays)==rays(6));
for floor={'plain','corridor'}
    c=rosamr.config(2,'Clean',21,'filter',floor{1});
    camera=rosamr.cameraSetup(c);
    picture=rosamr.renderCamera(c.world.spawn,c.robot.wheels.radius,c.world,camera);
    assert(isa(picture,'uint8') && isequal(size(picture),[480 640 3]));
    lanes=rosamr.detectLanes(picture,c.lane_detector_node);
    assert(lanes(1,1)==1 && abs(lanes(1,2))<.01);
end
plant=rosamr.Plant(c);plant.rates=[3 3];
for k=1:100, plant.advance(); end
assert(abs(plant.pose(1)-(.15+.1*3*.0425))<1e-12 && abs(plant.angles(1)-.3)<1e-12);
assert(plant.z==c.robot.wheels.radius);
fprintf('PASS 1 ms rolling plant, source geometry, 11-ray ToF (%.4f m), RGB plain and corridor\n',known);
end
