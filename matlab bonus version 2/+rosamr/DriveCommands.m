classdef DriveCommands < handle
    % diff_drive_controller_node.py and its two-joint bridge.
    properties
        cfg
        lastCommand=NaN
        active=false
        yaw=NaN
    end
    methods
        function obj=DriveCommands(c), obj.cfg=c; end
        function odometry(obj,m), obj.yaw=m.pose(3); end
        function rates=command(obj,t,body)
            obj.lastCommand=t;
            rates=[0 0]; obj.active=false;
            if ~all(isfinite([body,obj.yaw])), return, end
            c=cos(obj.yaw); s=sin(obj.yaw);
            xy=body(1:2)*[c s;-s c];
            speed=xy*[c;s];
            if abs(xy*[-s;c])>1e-6, return, end
            rates=(speed+[-1 1]*obj.cfg.wheel_track_m/2*body(3))/obj.cfg.wheel_radius_m;
            obj.active=true;
        end
        function rates=watchdog(obj,t)
            rates=[];
            if obj.active && t-obj.lastCommand>=obj.cfg.command_timeout_sec
                obj.active=false; rates=[0 0];
            end
        end
    end
end
