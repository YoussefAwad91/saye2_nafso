function local = task1TruthInLocalFrame(poses)
%TASK1TRUTHINLOCALFRAME Align truth to its start for offline error and plotting.
yaw = poses(1, 3);
rotation = [cos(yaw), -sin(yaw); sin(yaw), cos(yaw)];
local = [(poses(:, 1:2) - poses(1, 1:2)) * rotation, wrapYaw(poses(:, 3) - yaw)];
end
