function [lateral, heading, headingSlope] = avoidanceReference(progress, shift, settings)
%AVOIDANCEREFERENCE Lateral shift, hold and settle along the local lane axis.
% headingSlope is the change in reference heading per metre of forward progress.
approach = settings.approachLength;
settle = settings.settleLength;
pass = approach + settings.holdLength;
clearance = sign(shift) * settings.clearanceShift;
if progress <= approach
    [blend, dBlend, ddBlend] = quinticBlend(progress / approach);
    lateral = clearance * blend;
    slope = clearance * dBlend / approach;
    second = clearance * ddBlend / approach^2;
elseif progress <= pass
    lateral = clearance;
    slope = 0;
    second = 0;
else
    [blend, dBlend, ddBlend] = quinticBlend((progress - pass) / settle);
    settleShift = shift - clearance;
    lateral = clearance + settleShift * blend;
    slope = settleShift * dBlend / settle;
    second = settleShift * ddBlend / settle^2;
end
heading = atan(slope);
headingSlope = second / (1 + slope^2);
end
