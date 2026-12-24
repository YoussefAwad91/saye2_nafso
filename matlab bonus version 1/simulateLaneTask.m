function result = simulateLaneTask(world, cfg, recordPlayback)
%SIMULATELANETASK Run the shared plant/sensor scheduler and log offline truth.
% The two controllers and estimator receive only measurements and narrow settings.
if nargin < 3
    recordPlayback = false;
end
avoidanceEnabled = world.task == 2;
cal = cameraCalibration(cfg);
drive.robot = struct('wheelRadius', cfg.robot.wheelRadius, 'track', cfg.robot.track);
dt = cfg.sim.dt;
plant = drive;
plant.sim.dt = dt;
localizationPeriod = round(1 / (cfg.localization.hz * dt));
controlPeriod = round(1 / (cfg.control.hz * dt));
yawLimit = cfg.control.maxAngularSpeed;
if avoidanceEnabled
    yawLimit = max(yawLimit, cfg.avoidance.maxAngularSpeed);
end
settleTime = yawLimit / cfg.control.maxAngularAcceleration;
maxTicks = ceil((cfg.control.timeout + settleTime) / dt) + controlPeriod;

pose = world.spawn;
wheelAngles = [0, 0];
wheelRates = [0, 0];
target = [0, 0];
command = [0, 0];
odometry = [];
controller = [];
encoders = [];
imu = [];
camera = [];
obstacle = [];
n = maxTicks + 1;
trace = struct('pose', zeros(n, 3), 'estimate', zeros(n, 3), ...
    'velocity', zeros(n, 2), 'cameraOffset', NaN(n, 1), 'progress', zeros(n, 1), ...
    'odometryUpdate', false(n, 1), 'controlUpdate', false(n, 1), ...
    'finishSegment', false(n, 1));
if avoidanceEnabled
    trace.range = NaN(n, 1);
    trace.detected = false(n, 1);
    trace.targetLane = repmat(cfg.mission.startLane, n, 1);
    trace.request = false(n, 1);
    trace.changeStart = false(n, 1);
    trace.changeComplete = false(n, 1);
    trace.rearmed = false(n, 1);
    trace.blocked = false(n, 1);
    trace.changeActive = false(n, 1);
    trace.referenceLateral = NaN(n, 1);
    trace.estimatedLateral = NaN(n, 1);
end

if recordPlayback
    cameraFrames = cell(n, 1);
    rangeFrames = cell(n, 1);
    modes = cell(n, 1);
    missionPhases = cell(n, 1);
    recordedWheelAngles = zeros(n, 2);
end

for tick = 0:maxTicks
    row = tick + 1;
    % Wheel velocities at the sampling instant are those of the preceding step.
    if recordPlayback
        [sample, ~, rangeView] = sampleSensors(tick, pose, wheelRates, wheelAngles, world, cal, cfg);
        if ~isempty(sample.camera)
            cameraFrames{row} = sample.camera;
        end
    else
        sample = sampleSensors(tick, pose, wheelRates, wheelAngles, world, cal, cfg);
    end
    if ~isempty(sample.encoders)
        encoders = sample.encoders;
        encoders.time = sample.time;
    end
    if ~isempty(sample.imu)
        imu = sample.imu;
        imu.time = sample.time;
    end
    if ~isempty(sample.camera)
        lanes = detectLanes(sample.camera, cal, cfg.perception.lane);
        lane = lanes.current;
        camera = struct('time', sample.time, 'available', lane.available, ...
            'lateralOffset', lane.lateralOffset, 'headingError', lane.headingError, ...
            'farthestX', NaN);
        if lane.available
            camera.farthestX = max(lane.ground(:, 1));
            trace.cameraOffset(row) = lane.lateralOffset;
        end
        if avoidanceEnabled
            camera.left = lanes.left;
            camera.right = lanes.right;
        end
    end
    if (avoidanceEnabled || recordPlayback) && ~isempty(sample.range)
        obstacle = detectObstacle(sample.range, cfg.perception.obstacleThreshold);
        obstacle.time = sample.time;
        obstacle.healthy = obstacle.valid || sample.range.distance == inf;
        if avoidanceEnabled
            trace.range(row) = obstacle.distance;
            trace.detected(row) = obstacle.detected;
        end
        if recordPlayback
            rangeView.obstacle = obstacle;
            rangeFrames{row} = rangeView;
        end
    end
    if mod(tick, localizationPeriod) == 0
        odometry = updateOdometry(odometry, sample.time, encoders, imu, drive, cfg.localization);
        trace.odometryUpdate(row) = true;
    end
    if mod(tick, controlPeriod) == 0
        if avoidanceEnabled
            [target, controller, event] = task2Controller(controller, sample.time, camera, ...
                obstacle, odometry, cfg.control, cfg.mission, cfg.avoidance);
            trace.request(row) = event.request;
            trace.changeStart(row) = event.start;
            trace.changeComplete(row) = event.complete;
            trace.rearmed(row) = event.rearmed;
            trace.referenceLateral(row) = event.lateralReference;
            trace.estimatedLateral(row) = event.lateralEstimate;
        else
            [target, controller] = task1Controller(controller, sample.time, camera, odometry, cfg.control);
        end
        trace.controlUpdate(row) = true;
    end

    % Condition yaw-rate setpoints on the physics clock, with ideal actuation.
    maxChange = cfg.control.maxAngularAcceleration * dt;
    delta = target(2) - command(2);
    command = [target(1), command(2) + max(-maxChange, min(maxChange, delta))];
    wheelRates = inverseDrive(command, drive);
    trace.pose(row, :) = pose;
    trace.estimate(row, :) = odometry.pose;
    trace.velocity(row, :) = forwardDrive(wheelRates, drive);
    trace.progress(row) = controller.progress;
    trace.finishSegment(row) = strcmp(controller.mode, 'finish_segment');
    if avoidanceEnabled
        trace.blocked(row) = strcmp(controller.mode, 'blocked');
        trace.changeActive(row) = strcmp(controller.mode, 'avoiding');
        if ~isempty(controller.mission)
            trace.targetLane(row) = controller.mission.targetLane;
        end
    end
    if recordPlayback
        modes{row} = controller.mode;
        recordedWheelAngles(row, :) = wheelAngles;
        if avoidanceEnabled && ~isempty(controller.mission)
            missionPhases{row} = controller.mission.phase;
        end
    end
    if strcmp(controller.mode, 'stopped') && all(command == 0)
        break
    end
    [~, wheelAngles] = simulateEncoders(wheelAngles, wheelRates, dt);
    pose = stepDrive(pose, wheelRates, plant);
end
fields = fieldnames(trace);
for k = 1:numel(fields)
    name = fields{k};
    trace.(name) = trace.(name)(1:row, :);
end
trace.time = (0:row-1)' * dt;
result = struct('world', world, 'trace', trace, 'controller', controller);
if recordPlayback
    result.playback.config = cfg;
    result.playback.cameraFrames = cameraFrames(1:row);
    result.playback.rangeFrames = rangeFrames(1:row);
    result.playback.modes = modes(1:row);
    result.playback.missionPhases = missionPhases(1:row);
    result.playback.wheelAngles = recordedWheelAngles(1:row, :);
end
end
