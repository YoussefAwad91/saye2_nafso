function [lateral,heading]=trajectory(progress,shift,clearance,c)
approach=c.lane_change_approach_length_m;
pass=c.obstacle_pass_distance_m;
total=c.lane_change_length_m;
if ~all(isfinite([progress,shift,clearance,approach,pass,total]))
    error('rosamr:trajectory:NonfiniteInput','Obstacle avoidance inputs must be finite.');
end
if ~(clearance>0 && clearance<=abs(shift))
    error('rosamr:trajectory:InvalidClearance','Clearance shift must be positive and within the lane shift.');
end
if ~(0<approach && approach<pass && pass<total)
    error('rosamr:trajectory:InvalidDistances','Avoidance distances must be strictly increasing.');
end
settle=total-pass;
holdOffset=sign(shift)*clearance;
if progress<=approach
    [b,d]=blend(progress/approach);
    lateral=holdOffset*b; heading=atan(holdOffset*d/approach);
elseif progress<=pass
    lateral=holdOffset; heading=0;
else
    [b,d]=blend((progress-pass)/settle);
    lateral=holdOffset+(shift-holdOffset)*b; heading=atan((shift-holdOffset)*d/settle);
end
end

function [b,d]=blend(x)
x=min(1,max(0,x));
b=6*x^5-15*x^4+10*x^3;
d=30*x^2*(1-x)^2;
end
