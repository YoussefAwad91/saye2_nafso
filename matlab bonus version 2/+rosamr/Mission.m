classdef Mission < handle
    properties
        cfg
        requiredSwitches
        targetLane
        finished=false
        completed=0
        laneStamp=NaN
        validRangeStamp=NaN
        odomStamp=NaN
        lanes=[]
        obstacleActive=false
        handled=false
        laneActive=false
        clear=0
        xy=[]
        switchedAt=[]
        waiting=false
        transitions=zeros(0,2)
    end
    methods
        function obj=Mission(cfg,required)
            obj.cfg=cfg; obj.requiredSwitches=required;
            obj.targetLane=double(strcmp(cfg.start_lane,'left'));
        end
        function picture(obj,t,lanes)
            obj.laneStamp=t; obj.lanes=lanes;
            obj.trySwitch(t);
        end
        function odometry(obj,odom)
            obj.odomStamp=odom.stamp; obj.xy=odom.pose(1:2);
            obj.rearm();
            if ~obj.finished && obj.xy(1)>=10.55 && obj.completed>=obj.requiredSwitches ...
                    && ~obj.laneActive && obj.targetLane==0
                obj.finished=true;
            end
        end
        function active(obj,value)
            if obj.laneActive && ~value, obj.completed=obj.completed+1; end
            obj.laneActive=value;
            if ~value, obj.rearm(); end
        end
        function obstacle(obj,t,reading,threshold)
            d=reading.distance;
            if isnan(d), return, end
            obj.validRangeStamp=t;
            if isfinite(d) && reading.minRange<=d && d<=min(reading.maxRange,threshold)
                obj.obstacleActive=true; obj.clear=0;
                obj.trySwitch(t);
            elseif obj.obstacleActive
                obj.clear=min(obj.clear+1,obj.cfg.clear_samples_required);
                obj.rearm();
            end
        end
        function [stop,lane]=publish(obj,now)
            age=now-[obj.laneStamp,obj.validRangeStamp,obj.odomStamp];
            fresh=all(age>=-.05 & age<=[.5,.3,.5]);
            stop=obj.finished || ~fresh || obj.waiting;
            lane=obj.targetLane;
        end
    end
    methods (Access=private)
        function trySwitch(obj,t)
            if ~obj.obstacleActive || obj.handled || isempty(obj.lanes) || obj.finished, return, end
            adjacent=obj.lanes(2+obj.targetLane,:);
            if ~obj.lanes(1,1) || ~adjacent(1) || ~(adjacent(4)>=obj.cfg.min_adjacent_confidence)
                obj.waiting=true;
                return
            end
            obj.targetLane=1-obj.targetLane; obj.handled=true;
            obj.switchedAt=obj.xy; obj.waiting=false;
            obj.transitions(end+1,:)=[t,obj.targetLane];
        end
        function rearm(obj)
            if ~obj.obstacleActive || obj.laneActive || obj.clear<obj.cfg.clear_samples_required, return, end
            if obj.handled && ~isempty(obj.xy) && ~isempty(obj.switchedAt) ...
                    && hypot(obj.xy(1)-obj.switchedAt(1),obj.xy(2)-obj.switchedAt(2))<obj.cfg.rearm_distance_m, return, end
            obj.obstacleActive=false; obj.handled=false; obj.clear=0; obj.switchedAt=[];
        end
    end
end
