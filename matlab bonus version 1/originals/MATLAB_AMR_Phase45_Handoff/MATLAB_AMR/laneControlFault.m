function reason = laneControlFault(time, camera, odom, settings)
%LANECONTROLFAULT Check the shared motion/camera watchdogs for either task.
reason = '';
if time >= settings.timeout
    reason = 'timeout';
elseif isempty(odom) || ~odom.valid || odom.time > time || time - odom.time > settings.odometryTimeout
    reason = 'stale_motion';
elseif isempty(camera) || camera.time > time || time - camera.time > settings.cameraTimeout
    reason = 'stale_camera';
end
end
