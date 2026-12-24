function [positionError, yawError] = localizationErrors(trace)
%LOCALIZATIONERRORS Offline errors at odometry updates, in the starting frame.
localPose = task1TruthInLocalFrame(trace.pose);
updates = trace.odometryUpdate;
positionError = vecnorm(trace.estimate(updates, 1:2) - localPose(updates, 1:2), 2, 2);
yawError = wrapYaw(trace.estimate(updates, 3) - localPose(updates, 3));
end
