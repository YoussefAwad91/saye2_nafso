function [sample, nextWheelAngles, rangeView] = sampleSensors(tick, pose, wheelRates, wheelAngles, world, cal, cfg)
%SAMPLESENSORS Sample ideal sensors at a zero-based, fixed-step tick.
% Feed nextWheelAngles back at the next tick. Non-due sensor fields are empty.
% The optional third output captures the sampled range beams for visualization.
validateattributes(tick, {'numeric'}, {'scalar', 'integer', 'nonnegative', 'finite'});
rangeView = [];
sample = struct('time', tick * cfg.sim.dt, ...
    'camera', [], 'range', [], 'imu', [], 'encoders', []);
[encoders, nextWheelAngles] = simulateEncoders(wheelAngles, wheelRates, cfg.sim.dt);
if due(tick, cfg.sensors.encoder.hz, cfg.sim.dt)
    sample.encoders = encoders;
end
if due(tick, cfg.sensors.imu.hz, cfg.sim.dt)
    sample.imu = simulateImu(pose, wheelRates, cfg);
end
if due(tick, cfg.sensors.camera.hz, cfg.sim.dt)
    sample.camera = renderCamera(pose, world, cal, cfg);
end
if due(tick, cfg.sensors.range.hz, cfg.sim.dt)
    if nargout > 2
        [sample.range, ~, rangeView] = simulateRange(pose, world, cfg);
    else
        sample.range = simulateRange(pose, world, cfg);
    end
end
end

function ready = due(tick, hz, dt)
stepCount = 1 / (hz * dt);
period = round(stepCount);
assert(period >= 1 && abs(stepCount - period) < 1e-10, ...
    'Sensor rate must be an integer number of fixed steps.');
ready = mod(tick, period) == 0;
end
