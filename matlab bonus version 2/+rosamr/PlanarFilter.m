classdef PlanarFilter < handle
    % Five-state filter in the pinned planar_filter.py.
    properties
        state
        P
        time = NaN
    end
    methods
        function obj = PlanarFilter(pose)
            obj.state = [pose(:);0;0];
            obj.P = diag([.002,.002,.005,.02,.01].^2);
        end
        function setSpeed(obj,value,variance)
            obj.state(5) = value;
            obj.P(5,:) = 0; obj.P(:,5) = 0;
            obj.P(5,5) = variance;
        end
        function setTurning(obj,value,variance)
            obj.state(4) = value;
            obj.P(4,:) = 0; obj.P(:,4) = 0;
            obj.P(4,4) = variance;
        end
        function ok = predictTo(obj,stamp)
            assert(isfinite(stamp),'Timestamp must be finite.');
            ok = true;
            if isnan(obj.time)
                obj.time = stamp;
                return
            end
            dt = stamp-obj.time;
            if dt < -1e-9 || dt > .5
                ok = false;
                return
            end
            if dt <= 0, return, end
            yaw = obj.state(3); omega = obj.state(4); speed = obj.state(5);
            a = yaw+.5*omega*dt;
            c = cos(a); s = sin(a);
            F = eye(5);
            F(1:2,3) = speed*dt*[-s;c];
            F(1:3,4) = [-.5*speed*s*dt^2;.5*speed*c*dt^2;dt];
            F(1:2,5) = dt*[c;s];
            Q = diag([1e-7,1e-7,1e-6,.09,0]*dt);
            Q(3,3) = Q(3,3)+.09*dt^3/3;
            Q(3,4) = .09*dt^2/2; Q(4,3) = Q(3,4);
            obj.state(1:2) = obj.state(1:2)+speed*dt*[c;s];
            obj.state(3) = wrapYaw(yaw+omega*dt);
            obj.P = F*obj.P*F'+Q;
            obj.time = stamp;
        end
        function rateUpdate(obj, rate, variance)
            assert(isfinite(rate) && isfinite(variance) && variance>0);
            K = obj.P(:,4)/(obj.P(4,4)+variance);
            obj.state = obj.state+K*(rate-obj.state(4));
            obj.state(3) = wrapYaw(obj.state(3));
            A = eye(5); A(:,4) = A(:,4)-K;
            obj.P = A*obj.P*A'+(K*K')*variance;
            obj.P = (obj.P+obj.P')*.5;
        end
    end
end
