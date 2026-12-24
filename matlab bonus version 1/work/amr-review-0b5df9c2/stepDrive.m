function nextPose = stepDrive(pose, wheelRates, cfg)
%STEPDRIVE Advance rear-axle pose [x y yaw] (m, m, rad) by cfg.sim.dt.
% Wheel rates [left right] (rad/s) are held constant over the step.
twist = forwardDrive(wheelRates, cfg);
halfTurn = twist(2) * cfg.sim.dt / 2;
distance = twist(1) * cfg.sim.dt;
if halfTurn ~= 0
    distance = distance * sin(halfTurn) / halfTurn;
end
midHeading = pose(3) + halfTurn;
nextPose = pose + [distance * cos(midHeading), distance * sin(midHeading), 2 * halfTurn];
end
