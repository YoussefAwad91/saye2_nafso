classdef TurnTrim < handle
    properties
        perMetre=0
        sent=[]
        limit=1.2
    end
    methods
        function restart(obj), obj.sent=[]; end
        function learn(obj,sent,measured,speed,dt)
            obj.sent(end+1)=sent;
            if numel(obj.sent)>9, obj.sent(1)=[]; end
            if numel(obj.sent)<9 || speed<.1 || ~isfinite(measured) || ~isfinite(speed), return, end
            pull=(measured-obj.sent(end-4))/speed;
            obj.perMetre=min(obj.limit,max(-obj.limit,obj.perMetre+(pull-obj.perMetre)*dt/3));
        end
        function rate=correct(obj,wanted,speed), rate=wanted-obj.perMetre*speed; end
    end
end
