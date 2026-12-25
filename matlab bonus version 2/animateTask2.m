function [fig, result] = animateTask2(varargin)
%ANIMATETASK2 Run Task 2 and show the robot, camera and sensor replay.
% Optional inputs are noise, seed, localization and floor.
[fig, result] = animateRos2Task(2, varargin{:});
end
