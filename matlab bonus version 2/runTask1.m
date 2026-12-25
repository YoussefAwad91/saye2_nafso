function result = runTask1(varargin)
%RUNTASK1 Run Task 1 with the pinned ROS 2 controller and localization.
% Optional inputs follow runRos2Task after the task number.
result = runRos2Task(1, varargin{:});
if nargout == 0
    disp(result.metrics);
end
end
