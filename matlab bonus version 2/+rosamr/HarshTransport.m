classdef HarshTransport < handle
    % Pinned tuning_noise.py FIFO and camera slot forwarding.
    properties (Access=private)
        seed
        model
        pending=zeros(0,4)
        index=0
        stopped=true
        resumeAfter=0
        frameSlot=NaN
    end
    methods
        function obj=HarshTransport(seed)
            obj.seed=seed; obj.model=rosamr.harshModel('scenario',seed);
        end
        function output=stop(obj,now,stopped)
            output=[];
            if obj.stopped || stopped, obj.resumeAfter=now; end
            obj.stopped=stopped;
            if stopped
                obj.pending=zeros(0,4); output=[0 0];
            end
        end
        function output=command(obj,now,stamp,rates)
            output=[];
            if numel(rates)~=2 || ~all(isfinite(rates))
                output=obj.stop(now,true); return
            end
            if all(abs(rates)<1e-12)
                obj.pending=zeros(0,4); obj.resumeAfter=now; output=rates; return
            end
            if obj.stopped || stamp<=obj.resumeAfter || now-stamp<-.05 || now-stamp>.4, return, end
            due=now+rosamr.harshModel('delay',obj.seed,obj.index);
            obj.index=obj.index+1;
            if ~isempty(obj.pending), due=max(due,obj.pending(end,1)); end
            obj.pending(end+1,:)=[due,stamp,rates];
        end
        function rates=drain(obj,now)
            ready=obj.pending(:,1)<=now;
            packets=obj.pending(ready,:); obj.pending(ready,:)=[];
            rates=zeros(0,2);
            if obj.stopped, return, end
            valid=now-packets(:,2)<=.4;
            if any(valid)
                scale=[rosamr.harshModel('traction',obj.seed,now,0),rosamr.harshModel('traction',obj.seed,now,1)];
                rates=packets(valid,3:4).*obj.model.motor_scales.*scale;
            end
        end
        function yes=image(obj,stamp)
            slot=fix(stamp*obj.model.camera_fps);
            yes=slot~=obj.frameSlot;
            if yes, obj.frameSlot=slot; end
        end
    end
end
