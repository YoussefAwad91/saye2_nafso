function twist = forwardDrive(wheelRates, cfg)
%FORWARDDRIVE [left right] (rad/s) -> rear-axle [forward m/s, yaw rad/s].
r = cfg.robot.wheelRadius;
track = cfg.robot.track;
twist = [r * sum(wheelRates) / 2, r * (wheelRates(2) - wheelRates(1)) / track];
end
