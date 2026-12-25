classdef RoadFrame < handle
    properties
        laneWidth
        lookahead
        poses=zeros(0,4)
        doubts=zeros(0,5)
        angle=NaN
        centre=NaN
        seen=NaN
    end
    methods
        function obj=RoadFrame(width,lookahead)
            obj.laneWidth=width; obj.lookahead=lookahead;
        end
        function addPose(obj,t,pose)
            obj.poses(end+1,:)=[t,pose];
            if size(obj.poses,1)>60, obj.poses(1,:)=[]; end
        end
        function yes=addPicture(obj,t,offset,heading,confidence)
            yes=false;
            if isempty(obj.poses) || confidence<.5 || ~isfinite(offset) || ~isfinite(heading) || abs(heading)>.3, return, end
            [age,k]=min(abs(obj.poses(:,1)-t));
            if age>.1, return, end
            pose=obj.poses(k,2:4);
            angle=wrapYaw(pose(3)+heading);
            error=offset-obj.lookahead*sin(heading);
            if isfinite(obj.angle)
                old=obj.centre-obj.across(pose(1:2));
                step=error+obj.laneWidth*rosamr.roundEven((old-error)/obj.laneWidth)-old;
                turn=wrapYaw(angle-obj.angle);
                if abs(turn)<=.12 && abs(step)<=.08
                    obj.doubts=zeros(0,5);
                    obj.angle=wrapYaw(obj.angle+.3*turn);
                    obj.centre=old+.3*step+obj.across(pose(1:2));
                    obj.seen=t; yes=true; return
                end
            end
            obj.doubts(end+1,:)=[t,pose(1:2),angle,error];
            if size(obj.doubts,1)>6, obj.doubts(1,:)=[]; end
            if size(obj.doubts,1)<6 || t-obj.doubts(1,1)>1.5, return, end
            first=obj.doubts(1,4);
            turns=wrapYaw(obj.doubts(:,4)-first); middle=median(turns);
            if max(abs(turns-middle))>.05, return, end
            angle=wrapYaw(first+middle);
            across=obj.doubts(:,5)+obj.doubts(:,2:3)*[-sin(angle);cos(angle)];
            centre=median(across);
            if max(abs(across-centre))>.04, return, end
            if isfinite(obj.angle)
                here=pose(1:2)*[-sin(angle);cos(angle)];
                old=obj.centre-obj.across(pose(1:2));
                centre=centre+obj.laneWidth*rosamr.roundEven((old-(centre-here))/obj.laneWidth);
            end
            obj.angle=angle; obj.centre=centre; obj.seen=t; yes=true;
            obj.doubts=zeros(0,5);
        end
        function v=across(obj,xy), v=xy*[-sin(obj.angle);cos(obj.angle)]; end
        function v=along(obj,xy), v=xy*[cos(obj.angle);sin(obj.angle)]; end
        function changeLane(obj,side), obj.centre=obj.centre+side*obj.laneWidth; end
        function [offset,heading]=errors(obj,pose)
            offset=obj.centre-obj.across(pose(1:2));
            heading=wrapYaw(obj.angle-pose(3));
        end
    end
end
