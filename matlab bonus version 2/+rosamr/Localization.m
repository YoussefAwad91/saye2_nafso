classdef Localization < handle
    % Timestamped wheel and gyro callbacks and publication from localization_node.py.
    properties
        cfg
        filter
        lastClock = 0
        last = [NaN NaN]
        invalid = false
        gyroBias = NaN
        calibrationStamp = NaN
        calibration = []
        pending = zeros(0,7)
    end
    methods
        function obj = Localization(cfg)
            obj.cfg = cfg;
            obj.reset();
        end
        function reset(obj)
            obj.filter = rosamr.PlanarFilter(obj.cfg.initial);
            obj.last = [NaN NaN];
            obj.invalid = false;
            obj.gyroBias = NaN;
            obj.calibrationStamp = NaN;
            obj.calibration = [];
            obj.pending = zeros(0,7);
        end
        function enqueue(obj, now, stamp, stream, data)
            obj.clock(now);
            if obj.fresh(now, stamp)
                data(end+1:3) = NaN;
                obj.pending(end+1,:) = [stamp,stream,data,0,0];
            end
        end
        function odom = publish(obj,now)
            obj.clock(now);
            due = obj.pending(:,1)<=now-.03;
            packets = sortrows(obj.pending(due,:),1); % sortrows is stable for equal stamps
            obj.pending(due,:) = [];
            for k=1:size(packets,1)
                row = packets(k,:);
                if row(2)==1
                    obj.wheels(now,row(1),row(3:4));
                else
                    obj.imu(now,row(1),row(3:5));
                end
            end
            odom = [];
            age = now-obj.last;
            if obj.invalid || ~all(age>=0 & age<=obj.cfg.sensor_timeout_sec), return, end
            t = obj.filter.time;
            stamp = fix(t)+fix((t-fix(t))*1e9)*1e-9;
            odom = struct('stamp',stamp,'pose',obj.filter.state(1:3)', ...
                'omega',obj.filter.state(4),'speed',obj.filter.state(5),'P',obj.filter.P);
        end
    end
    methods (Access=private)
        function clock(obj,now)
            if now<obj.lastClock-.001, obj.reset(); end
            obj.lastClock = now;
        end
        function yes = fresh(obj, now, stamp)
            age = now-stamp;
            yes = age>=-.05 && age<=obj.cfg.sensor_timeout_sec;
        end
        function yes = accept(obj, now, stamp, stream)
            yes = false;
            if ~obj.fresh(now,stamp) || stamp<=obj.last(stream) || obj.invalid, return, end
            if stamp-obj.filter.time>.5
                obj.invalid = true;
                return
            end
            if ~obj.filter.predictTo(stamp), return, end
            obj.last(stream) = stamp;
            yes = true;
        end
        function wheels(obj,now,stamp,rates)
            if ~all(isfinite(rates)), return, end
            previous = obj.last(1);
            if ~obj.accept(now,stamp,1), return, end
            dt = .02;
            if ~isnan(previous), dt = stamp-previous; end
            r = obj.cfg.wheel_radius_m; track = obj.cfg.wheel_track_m;
            dv = (2*pi*r/obj.cfg.encoder_cpr)^2/6;
            obj.filter.setSpeed(r*sum(rates)/2,dv/(2*dt^2)+.005^2);
            variance = 2*dv/(track^2*dt^2)+.01^2;
            turning = r*(rates(2)-rates(1))/track;
            if strcmp(obj.cfg.position_from,'wheels')
                obj.filter.setTurning(turning,variance);
            else
                obj.filter.rateUpdate(turning,variance);
            end
        end
        function imu(obj,now,stamp,data)
            rate=data(1); variance=data(2); covariance0=data(3);
            if ~isfinite(rate) || covariance0<0 || ~isfinite(variance) || variance<0, return, end
            if isnan(obj.gyroBias)
                if abs(obj.filter.state(5))>.005
                    obj.calibration=[];
                    return
                end
                if ~obj.fresh(now,stamp) || stamp<=obj.calibrationStamp, return, end
                obj.calibrationStamp=stamp;
                obj.calibration(end+1)=rate;
                if numel(obj.calibration)<50, return, end
                obj.gyroBias=mean(obj.calibration);
            end
            if obj.accept(now,stamp,2) && strcmp(obj.cfg.position_from,'filter')
                obj.filter.rateUpdate(rate-obj.gyroBias,max(variance,1e-6));
            end
        end
    end
end
