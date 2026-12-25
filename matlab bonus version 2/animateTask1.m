function [fig, result] = animateTask1(varargin)
%ANIMATETASK1 Run Task 1 and show the robot, camera and sensor replay.
% Optional inputs are noise, seed, localization and floor.
[fig, result] = animateRos2Task(1, varargin{:});
end
