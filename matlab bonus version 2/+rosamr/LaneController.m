classdef LaneController < handle
    properties
        cfg
        road
        trim
        odom=[]
        lanes=[]
        laneStamp=NaN
        stopStamp=NaN
        stopped=true
        failed=false
        requested=NaN
        applied=NaN
        change=[]
        activeEvents=[]
        settled=0
        lastOmega=0
        maxOffset
        centreOffset
    end
    methods
        function obj=LaneController(c)
            obj.cfg=c;
            obj.maxOffset=c.lane_width_m/2-c.robot_width_m/2-c.lane_boundary_margin_m;
            obj.centreOffset=c.lane_center_offset_factor*c.lane_width_m;
            obj.road=rosamr.RoadFrame(c.lane_width_m,c.camera_lookahead_m);
            obj.trim=rosamr.TurnTrim();
        end
        function stop(obj,now,value)
            obj.stopped=value; obj.stopStamp=now;
        end
        function picture(obj,now,stamp,lanes)
            obj.laneStamp=stamp; obj.lanes=lanes;
            if lanes(1,1), obj.road.addPicture(stamp,lanes(1,2),lanes(1,3),lanes(1,4)); end
            obj.tryStart(now);
        end
        function odometry(obj,now,message)
            obj.odom=message;
            obj.road.addPose(message.stamp,message.pose);
            obj.tryStart(now);
        end
        function target(obj,now,lane)
            if lane~=0 && lane~=1, return, end
            if isnan(obj.requested)
                obj.requested=lane; obj.applied=lane; return
            end
            obj.requested=lane;
            obj.tryStart(now);
        end
        function rates=command(obj,now)
            rates=[0,0]; c=obj.cfg;
            if obj.stopped || obj.failed || ~fresh(now,obj.stopStamp,.5) || isempty(obj.odom) ...
                    || ~fresh(now,obj.odom.stamp,.3) || ~fresh(now,obj.laneStamp,.5)
                obj.lastOmega=0; return
            end
            if ~isempty(obj.change)
                [turn,speed]=obj.track(now);
                if obj.failed, return, end
                if ~isempty(turn)
                    rates=[obj.feedback(speed),obj.limit(turn,speed)];
                    return
                end
            end
            lane=nearest(obj.lanes,c.min_adjacent_confidence);
            if isempty(lane), obj.lastOmega=0; return, end
            offset=lane(2); heading=lane(3);
            if isfinite(obj.road.angle) && now-obj.road.seen<=1
                [offset,heading]=obj.road.errors(obj.odom.pose);
                offset=offset+c.camera_lookahead_m*sin(heading);
            end
            offset=offset+obj.centreOffset;
            ratio=min(abs(offset)/obj.maxOffset,1);
            speed=c.cruise_speed_mps*(1-(1-c.min_lane_speed_ratio)*ratio^2);
            turn=speed*(c.heading_gain*heading+atan2(c.lateral_gain*offset,speed));
            turn=clip(turn,c.max_lane_follow_angular_speed_rps);
            rates=[obj.feedback(speed),obj.limit(turn,speed)];
        end
        function events=takeActiveEvents(obj), events=obj.activeEvents; obj.activeEvents=[]; end
    end
    methods (Access=private)
        function tryStart(obj,now)
            if isnan(obj.requested) || obj.requested==obj.applied || ~isempty(obj.change) ...
                    || isempty(obj.lanes) || isempty(obj.odom) || ~isfinite(obj.road.angle), return, end
            side=2*obj.requested-1;
            adjacent=obj.lanes(3-obj.requested,:);
            if ~obj.lanes(1,1) || ~adjacent(1) || adjacent(4)<obj.cfg.min_adjacent_confidence ...
                    || adjacent(4)>1 || ~all(isfinite(adjacent([2 4]))) || side*adjacent(2)<=0, return, end
            if ~fresh(now,obj.laneStamp,.5) || ~fresh(now,obj.odom.stamp,.3) || ~all(isfinite(obj.odom.pose)), return, end
            offset=obj.road.errors(obj.odom.pose);
            shift=clip(offset+side*obj.cfg.lane_width_m+obj.centreOffset,obj.cfg.lane_width_m+obj.maxOffset);
            if abs(shift)<.001 || shift*adjacent(2)<=0, return, end
            obj.road.changeLane(side);
            obj.change=struct('origin',obj.odom.pose(1:2),'shift',shift, ...
                'clearance',min(obj.cfg.obstacle_clearance_shift_m,abs(shift)));
            obj.applied=obj.requested;
            obj.activeEvents(end+1)=true;
        end
        function [turn,speed]=track(obj,now)
            c=obj.cfg; change=obj.change;
            progress=obj.road.along(obj.odom.pose(1:2)-change.origin);
            [centre,road]=obj.road.errors(obj.odom.pose);
            centre=centre+obj.centreOffset;
            speed=c.cruise_speed_mps;
            turn=[];
            [desired,head]=rosamr.trajectory(progress,change.shift,change.clearance,c);
            lateralError=centre-(change.shift-desired);
            headingError=wrapYaw(road+head);
            if progress>=c.lane_change_length_m && abs(lateralError)<=.025 && abs(headingError)<=.06
                obj.settled=obj.settled+1;
            else
                obj.settled=0;
            end
            late=progress-c.lane_change_length_m;
            if late>.2, speed=speed*.6; end
            inside=abs(centre)<=obj.maxOffset && abs(road)<=.15;
            if late>.8 && ~(inside && now-obj.road.seen<=1)
                obj.failed=true; return
            end
            if obj.settled>=5 || late>.8
                obj.change=[];
                obj.activeEvents(end+1)=false;
                obj.tryStart(now);
                return
            end
            fade=.4*(c.lane_change_length_m-c.obstacle_pass_distance_m);
            q=min(1,max(0,(progress-(c.lane_change_length_m-fade))/fade));
            blend=6*q^5-15*q^4+10*q^3;
            gain=c.lane_change_heading_gain+(c.lane_change_settle_heading_gain-c.lane_change_heading_gain)*blend;
            [~,next]=rosamr.trajectory(progress+.01,change.shift,change.clearance,c);
            [~,prev]=rosamr.trajectory(progress-.01,change.shift,change.clearance,c);
            turn=speed*((next-prev)/.02+gain*headingError+atan2(c.lateral_gain*lateralError,speed));
            if abs(turn)>c.max_angular_speed_rps
                factor=max(.5,c.max_angular_speed_rps/abs(turn));
                speed=speed*factor; turn=turn*factor;
            end
        end
        function v=feedback(obj,reference)
            measured=obj.odom.speed;
            if ~isfinite(measured), v=0; return, end
            v=max(0,min(obj.cfg.cruise_speed_mps*1.2,reference+.4*(reference-measured)));
        end
        function omega=limit(obj,raw,speed)
            c=obj.cfg; dt=1/c.control_rate_hz;
            if obj.lastOmega~=0
                obj.trim.learn(obj.lastOmega,obj.odom.omega,obj.odom.speed,dt);
            else
                obj.trim.restart();
            end
            wanted=obj.trim.correct(clip(raw,c.max_angular_speed_rps),speed);
            absolute=c.max_angular_speed_rps+obj.trim.limit*c.cruise_speed_mps;
            previous=clip(obj.lastOmega,absolute);
            omega=previous+clip(clip(wanted,absolute)-previous,c.max_angular_acceleration_rps2*dt);
            obj.lastOmega=omega;
        end
    end
end

function yes=fresh(now,stamp,limit)
yes=now-stamp>=-.05 && now-stamp<=limit;
end

function y=clip(x,lim), y=max(-lim,min(lim,x)); end

function lane=nearest(lanes,conf)
valid=lanes(:,1)~=0 & lanes(:,4)>=conf;
lane=[];
if ~any(valid), return, end
adj=find(valid(2:3))+1;
if valid(1) && ~isempty(adj)
    [~,i]=min(abs(lanes(adj,2)));
    closest=adj(i);
    if abs(lanes(closest,2))+.05>=abs(lanes(1,2)), lane=lanes(1,:); else, lane=lanes(closest,:); end
else
    indices=find(valid);
    [~,i]=min(abs(lanes(indices,2))); lane=lanes(indices(i),:);
end
end
