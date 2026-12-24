function cal = cameraCalibration(cfg)
%CAMERACALIBRATION Pinhole intrinsics and axle-frame mounting calibration.
camera = cfg.sensors.camera;
cal.imageSize = camera.imageSize;
cal.principal = (fliplr(cal.imageSize) + 1) / 2; % 1-based [column row] pixels
cal.focal = cal.imageSize(2) / (2 * tan(camera.hfov / 2)); % square pixels
cal.position = camera.position;
opticalToSensor = [0, 0, 1; -1, 0, 0; 0, -1, 0]; % optical right, down, forward
cal.opticalToAxle = sensorRotation(camera.rpy) * opticalToSensor;
cal.groundZ = -cfg.robot.axleHeight; % flat ground in rear-axle coordinates
cal.clip = camera.clip; % optical depth in metres
end
