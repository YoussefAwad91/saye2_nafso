classdef Plant < handle
    % Planar velocity joints with optional source-inertial Coulomb-limited rolling.
    % Gazebo's articulated contact solver is not called in the standalone run.
    properties
        pose
        z
        rates=[0 0]
        angles=[0 0]
        speed=0
        omega=0
        accelX=0
        contact=false
        rolling=[]
        wheelTorque=[0 0]
    end
    properties (Access=private)
        c
        zSpeed=0
        boxes
        geometry
        previousRates=[0 0]
    end
    methods
        function obj=Plant(c)
            obj.c=c; obj.pose=c.world.spawn; obj.z=c.world.spawnZ;
            [obj.geometry,world]=rosamr.legacyGeometry(c,c.world.step);
            obj.boxes=world.obstacles;
            if isfield(c,'plantModel') && strcmp(c.plantModel,'traction')
                obj.rolling=rosamr.rollingProperties(c.robot,c.parts,c.world.step);
                if strcmp(c.floor,'corridor')
                    solid=c.corridor.collision_boxes;
                    % Keep only wall/door solids that overlap the planar robot's height.
                    top=c.robot.wheels.radius+c.robot.bracket.position(3)+c.robot.bracket.size(3)/2;
                    solid=solid(solid(:,5)<top & solid(:,6)>0,:);
                    obj.boxes=[obj.boxes;solid(:,1:4)];
                end
            end
        end
        function advance(obj)
            dt=obj.c.world.step;
            wheels=obj.c.robot.wheels;
            previousSpeed=obj.speed;
            obj.contact=false;
            if obj.z>wheels.radius
                obj.zSpeed=obj.zSpeed-9.8*dt;
                obj.z=max(wheels.radius,obj.z+obj.zSpeed*dt);
            end
            obj.angles=obj.angles+obj.rates*dt;
            v=wheels.radius*sum(obj.rates)/2;
            w=wheels.radius*(obj.rates(2)-obj.rates(1))/wheels.track;
            if ~isempty(obj.rolling)
                [body,J]=rosamr.rollingStep([obj.speed;obj.omega],[v;w],obj.rolling,dt,obj.z<=wheels.radius);
                v=body(1); w=body(2);
                obj.wheelTorque=(obj.rolling.wheelSpinInertia*(obj.rates-obj.previousRates)+wheels.radius*J')/dt;
                obj.previousRates=obj.rates;
            end
            if v~=0 || w~=0
                half=w*dt/2;
                travel=v*dt;
                if half~=0, travel=travel*sin(half)/half; end
                turn=obj.pose(3)+half;
                next=obj.pose+[travel*cos(turn),travel*sin(turn),2*half];
                candidates=obj.boxes(next(1)>=obj.boxes(:,1)-.25 & next(1)<=obj.boxes(:,2)+.25 ...
                    & next(2)>=obj.boxes(:,3)-.25 & next(2)<=obj.boxes(:,4)+.25,:);
                if blocked(next,candidates,obj.geometry)
                    obj.contact=true;
                    if isempty(obj.rolling)
                        next=obj.pose;
                    else
                        % Advance to the last non-overlapping pose inside this physics step.
                        % Suppress motion into an unresolved contact; no rebound model.
                        low=0; high=1; change=next-obj.pose;
                        for k=1:10
                            fraction=(low+high)/2;
                            if blocked(obj.pose+fraction*change,candidates,obj.geometry)
                                high=fraction;
                            else
                                low=fraction;
                            end
                        end
                        next=obj.pose+low*change;
                    end
                    v=0; w=0;
                end
                obj.pose=next;
            end
            obj.speed=v; obj.omega=w;
            obj.accelX=(v-previousSpeed)/dt-obj.c.robot.sensors.imu.x*w*w;
        end
    end
end

function yes=blocked(pose,boxes,geometry)
yes=false;
if isempty(boxes), return, end
shape=robotGeometry(pose,geometry);
for k=1:size(boxes,1)
    if intersects(shape,boxes(k,:)), yes=true; return, end
end
end

function yes=intersects(shape,b)
low=b([1,3]); high=b([2,4]);
near=min(max(shape.casterCenter,low),high);
yes=norm(near-shape.casterCenter)<=shape.casterRadius;
if yes, return, end
corners=[low;high(1),low(2);high;low(1),high(2)];
for k=1:size(shape.polygons,3)
    polygon=shape.polygons(:,:,k);
    directions=[eye(2);polygon([2 4],:)-polygon(1,:)];
    a=polygon*directions'; q=corners*directions';
    if all(max(a,[],1)>=min(q,[],1) & max(q,[],1)>=min(a,[],1))
        yes=true; return
    end
end
end
