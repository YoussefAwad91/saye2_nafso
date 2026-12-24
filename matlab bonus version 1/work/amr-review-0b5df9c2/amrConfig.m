function cfg = amrConfig()
%AMRCONFIG Simulation constants and provenance. Paths are relative to the ROS2 root.
% Values are transcribed here. No ROS2 files are read at runtime.

cfg.source.robot = 'src/description/config/robot_params.yaml';
cfg.source.urdf = 'src/description/urdf/robot.urdf.xacro';
cfg.source.kinematics = 'src/kinematics/kinematics/diff_drive.py';
cfg.source.sim = 'src/gazebo/config/sim_params.yaml';
cfg.source.world = {'src/gazebo/worlds/task1_lane.sdf', ...
                    'src/gazebo/worlds/task2_two_lane.sdf'};
cfg.source.launch = 'src/gazebo/launch/sim.launch.py';

% robot + urdf: chassis box [length, width, height] and vertical center offset (m).
cfg.robot.chassisSize = [0.20, 0.12, 0.05];
cfg.robot.chassisCenterZ = 0.02;
% robot + urdf: drive-wheel cylinder radius, axial width, and center track (m).
cfg.robot.wheelRadius = 0.035;
cfg.robot.wheelWidth = 0.020;
cfg.robot.track = 0.160;
% robot + urdf: source axle and front/rear caster positions in the chassis frame (m).
cfg.ros.axleX = 0;
cfg.ros.casterX = [0.08, -0.08];
cfg.robot.casterRadius = 0.015;

% Phase 1 correction: the drive axle replaces the original rear support.
% All model coordinates below are in the new rear-axle frame (x forward).
cfg.robot.axleXInChassis = cfg.ros.casterX(2);
cfg.robot.chassisCenterX = -cfg.robot.axleXInChassis;
cfg.robot.casterCenterX = cfg.ros.casterX(1) - cfg.robot.axleXInChassis;
cfg.robot.casterCenterZ = cfg.robot.casterRadius - cfg.robot.wheelRadius;
cfg.robot.axleHeight = cfg.robot.wheelRadius; % m above ground, ideal rolling
cfg.robot.maxWidth = 0.30; % m, Phase 1 requirement

% sim: nominal lane width (m). worlds: shared tape and floor box geometry (m).
cfg.road.laneWidth = 0.40;
cfg.road.x = [0, 10];        % tape centered at x=5 with length 10
cfg.road.tapeWidth = 0.02;
cfg.road.tapeThickness = 0.002;
cfg.road.floorCenter = [5, 0, -0.05];
cfg.road.floorSize = [14, 4, 0.10];

% worlds: tape center y, obstacle centers [x,y,z], and obstacle box size (m).
cfg.task(1).tapeY = [-0.20, 0.20];
cfg.task(1).obstacleCenters = zeros(0, 3);
cfg.task(2).tapeY = [-0.40, 0, 0.40];
cfg.task(2).obstacleCenters = [4, -0.20, 0.10; 8, 0.20, 0.10];
cfg.road.obstacleSize = [0.20, 0.20, 0.20];

% launch: spawn x, y (m) and yaw (rad). MATLAB assigns these to the rear axle.
cfg.road.nominalStartX = 0.15; % m, fixed longitudinal starting reference
cfg.task(1).spawn = [cfg.road.nominalStartX, 0, 0];
cfg.task(2).spawn = [cfg.road.nominalStartX, -0.20, 0];
cfg.ros.spawnZ = 0.04; % m, Gazebo's initial drop clearance
cfg.ros.physicsStep = 0.001; % s, both SDF worlds
cfg.sim.dt = 0.01; % s, Phase 1 fixed step with exact constant-wheel-rate integration
cfg.road.finishX = 10; % m, rear-axle finish criterion specified for Phase 1

% robot + urdf: mounts [x y z] (m) in the original chassis-centered frame.
% RPY is in radians. Positive pitch points the sensor forward axis downward.
cfg.ros.cameraPosition = [0.08, 0, 0.12];
cfg.ros.imuPosition = [0, 0, 0.03];
cfg.ros.rangePosition = [0.105, 0, 0.02];
axleShift = [cfg.robot.chassisCenterX, 0, 0];
cfg.sensors.camera.position = cfg.ros.cameraPosition + axleShift;
cfg.sensors.imu.position = cfg.ros.imuPosition + axleShift;
cfg.sensors.range.position = cfg.ros.rangePosition + axleShift;
cfg.sensors.camera.rpy = [0, 0.5236, 0];
cfg.sensors.imu.rpy = [0, 0, 0];
cfg.sensors.range.rpy = [0, 0, 0];

% robot: camera size [height width] in pixels, horizontal FOV (rad), and clips (m).
cfg.sensors.camera.imageSize = [480, 640];
cfg.sensors.camera.hfov = 1.4;
cfg.sensors.camera.clip = [0.05, 10];
cfg.ros.cameraHz = 30; % ROS2 source rate, superseded for Phase 2

% robot + urdf: five horizontal rays across total FOV (rad), range limits (m),
% and nominal distance resolution (m). ROS encoder ticks/revolution are unspecified.
cfg.sensors.range.rayCount = 5;
cfg.sensors.range.fov = 0.26;
cfg.sensors.range.limits = [0.02, 4.0];
cfg.sensors.range.resolution = 0.01;

% Phase 2 sampling rates (Hz); rate and IMU also match robot_params.yaml.
cfg.sensors.camera.hz = 20;
cfg.sensors.range.hz = 20;
cfg.sensors.imu.hz = 100;
cfg.sensors.encoder.hz = 100;

% sim + lane_detector_node.py: scanline settings, in grayscale counts, pixels,
% or image fractions as named. Nominal lane width is a calibration prior (m).
cfg.source.laneDetector = 'src/perception/perception/lane_detector_node.py';
cfg.source.obstacleDetector = 'src/perception/perception/obstacle_detector_node.py';
cfg.source.scanAdapter = 'src/gazebo/scripts/scan_to_range.py';
cfg.perception.lane.nominalWidth = cfg.road.laneWidth;
cfg.perception.lane.roiTopFraction = 0.15;
cfg.perception.lane.blackThreshold = 70;
cfg.perception.lane.minRunPixels = 2;
cfg.perception.lane.minSeparationFraction = 0.03;
cfg.perception.lane.maxRunFraction = 0.12;
cfg.perception.lane.maxPairFraction = 0.80;
cfg.perception.lane.minRows = 8;
cfg.perception.lane.fullConfidenceFraction = 0.20;
% Phase 2 image-track association and ground fit settings.
cfg.perception.lane.maxRowGap = 4; % rows between matched scanline features
cfg.perception.lane.widthFactors = [0.65, 1.45]; % accepted ground width / nominal width
cfg.perception.lane.minFitSpan = 0.08; % m, minimum observed longitudinal span
cfg.perception.lane.currentEdgeAllowance = 0.02; % m, uncertainty at the lane edge
cfg.perception.lane.maxAdjacentHeadingDiff = 0.15; % rad
cfg.perception.obstacleThreshold = 1.5; % m, sim obstacle detection distance

% Phase 3 ROS2 sources and rates (Hz). The simulation stops on stale motion
% measurements sooner than the ROS2 localization watchdog (0.5 s).
cfg.source.localization = 'src/localization/localization/localization_node.py';
cfg.source.laneControl = 'src/control/control/lane_controller_node.py';
cfg.source.laneControlMath = 'src/control/control/trajectory.py';
cfg.localization.hz = 50;
cfg.localization.sensorTimeout = 0.10; % s, Phase 3 encoder and IMU age limit

% sim_params.yaml: normal lane keeping parameters.
cfg.control.hz = 20;
cfg.control.cruiseSpeed = 0.25; % m/s
cfg.control.lateralGain = 2.5; % 1/s
cfg.control.headingGain = 1.5; % rad/m in the yaw-rate law
cfg.control.maxAngularSpeed = 0.15; % rad/s
cfg.control.maxAngularAcceleration = 0.8; % rad/s^2
cfg.control.minSpeedRatio = 0.8;
cfg.control.boundaryMargin = 0.02; % m
cfg.control.maxCenterOffset = cfg.road.laneWidth / 2 ...
    - (cfg.robot.track + cfg.robot.wheelWidth) / 2 - cfg.control.boundaryMargin;

% Phase 3: sensor-only heading filter, watchdogs and finish continuation.
cfg.control.headingFilterTime = 0.25; % s, lane direction filter time constant
cfg.control.cameraTimeout = 0.15; % s, maximum age of the latest frame
cfg.control.odometryTimeout = 0.06; % s, maximum age of an odometry publication
cfg.control.finishDistance = cfg.road.finishX - cfg.road.nominalStartX; % m, fixed local target
cfg.control.finishWindow = 0.85; % m, maximum remaining distance at lane loss
cfg.control.finishViewLimit = 0.65; % m, maximum observed lane extent before expected loss
cfg.control.finishHeadingLimit = 0.12; % rad, maximum heading error at lane loss
cfg.control.blindTimeLimit = 4.5; % s, maximum continuation without tape
cfg.control.timeout = 60; % s, autonomous run deadline

% Phase 4: algorithm references. New mission and maneuver tuning is local to MATLAB.
cfg.source.mission = 'src/control/control/mission_manager_node.py';
cfg.source.missionLogic = 'src/control/control/mission_logic.py';
cfg.mission.startLane = 0; % 0 = right, 1 = left
cfg.mission.minConfidence = 0.25; % fraction of scanline support
cfg.mission.clearSamples = 3; % requested count of distinct clear messages
cfg.mission.rearmDistance = 2.2; % m, requested displacement from the last request
cfg.mission.rangeTimeout = 0.15; % s, maximum delivered range age

% Independent maneuver settings. Clearance places the rear axle far enough
% across the divider for the full wheel span plus 0.03 m of lateral margin.
cfg.avoidance.clearanceShift = cfg.road.laneWidth / 2 ...
    + (cfg.robot.track + cfg.robot.wheelWidth) / 2 + 0.03; % m
cfg.avoidance.approachLength = 1.35; % m, shift before the front-range horizon
cfg.avoidance.holdLength = 0.50; % m
cfg.avoidance.settleLength = 0.90; % m
cfg.avoidance.speed = 0.22; % m/s
cfg.avoidance.lateralGain = 3.0; % 1/s
cfg.avoidance.headingGain = 5.5;
cfg.avoidance.settleHeadingGain = 2.0;
cfg.avoidance.headingFadeFraction = 0.50;
cfg.avoidance.maxAngularSpeed = 0.27; % rad/s
cfg.avoidance.maxShift = cfg.road.laneWidth + cfg.control.maxCenterOffset; % m
cfg.avoidance.emergencyRange = 0.12; % m, from the forward range sensor
end
