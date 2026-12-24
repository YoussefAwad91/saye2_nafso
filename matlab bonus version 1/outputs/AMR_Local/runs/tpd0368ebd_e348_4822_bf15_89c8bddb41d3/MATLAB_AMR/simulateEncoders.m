function [encoders, nextAngles] = simulateEncoders(angles, wheelRates, dt)
%SIMULATEENCODERS Read ideal angles (rad) and rates (rad/s) in left,right order.
% Rates held over the coming step advance the actual joint angles.
encoders = struct('angles', angles, 'angularVelocity', wheelRates);
nextAngles = angles + dt * wheelRates;
end
