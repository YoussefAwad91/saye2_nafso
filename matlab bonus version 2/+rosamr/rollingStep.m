function [q,impulse]=rollingStep(current,target,model,dt,grounded)
%ROLLINGSTEP Match the commanded rim speeds if static traction can do so.
% With slip, minimize post-impulse relative kinetic energy under both Coulomb bounds.
centripetal=model.mass*model.centre(1)*current(2)*[-current(2);current(1)];
free=current-dt*(model.inverseMass*centripetal);
q=free;
impulse=zeros(2,1);
if ~grounded, return, end
W=model.effectiveInverseMass;
slip=model.A*(target-free);
u=W\slip;
limit=model.maxImpulse;
if all(abs(u)<=limit)
    q=target;
    impulse=u;
    return
end
best=Inf;
for axis=1:2
    other=3-axis;
    for side=[-1,1]
        trial=zeros(2,1);
        trial(axis)=side*limit(axis);
        trial(other)=max(-limit(other),min(limit(other), ...
            (slip(other)-W(other,axis)*trial(axis))/W(other,other)));
        cost=trial'*W*trial/2-trial'*slip;
        if cost<best
            best=cost;
            impulse=trial;
        end
    end
end
q=free+model.massImpulse*impulse;
end
