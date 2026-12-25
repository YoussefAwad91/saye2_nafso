function result = runTask2(varargin)
%RUNTASK2 Run Task 2 with the pinned ROS 2 controller and localization.
% Optional inputs follow runRos2Task after the task number.
result = runRos2Task(2, varargin{:});
if nargout == 0
    disp(result.metrics);
end
end
