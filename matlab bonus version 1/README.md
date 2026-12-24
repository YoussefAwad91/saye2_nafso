# MATLAB AMR

## Run the selected Phase 5 simulation

Open this folder in local MATLAB. Run `animateTask1` for lane following or `animateTask2` for sensor-triggered obstacle avoidance. Each command prints metrics, plots measurements and opens an interactive replay. Use `a=runTask1();` or `b=runTask2();` for numeric results.

The current verification is in `Phase5_Report.md`. Open `evidence/speed_trials.csv` for the speed comparison and `evidence/regression_resumed.log` for the 31 test groups and both viewers. Earlier phase notes below describe the handoff configuration.

## Phase 1 model, worlds and evaluator

Open this folder in MATLAB and run `runPhase1Tests` to repeat the checks or `exportWorlds` to regenerate the scaled PNGs. Validation used MATLAB R2024a on Windows. The functions use base MATLAB and run independently of ROS2. `phase1_test_results.txt` contains the MATLAB batch output.

| Files | Purpose |
|---|---|
| `amrConfig.m` | Central constants, units, explanations and repository-relative ROS2 source paths |
| `makeWorld.m` | Task geometry, spawn poses, tape, obstacles and finish |
| `forwardDrive.m`, `inverseDrive.m`, `stepDrive.m` | Ideal differential-drive equations and exact integration for rates held during each 0.01 s step |
| `robotGeometry.m`, `evaluateRun.m` | Oriented chassis and wheels, independent scoring of the pose log |
| `plotWorld.m`, `exportWorlds.m` | Equal-scale maps and robot detail, exported as `task1_world.png` and `task2_world.png` |
| `runPhase1Tests.m` | Analytical motion, kinematics, geometry and event checks |

## ROS2 values reused

The chassis is a 0.20 × 0.12 × 0.05 m box. The drive wheels have a 0.035 m radius, 0.020 m width and 0.160 m track, giving 0.180 m total robot width. The front caster retains its 0.015 m radius. The YAML supplies these dimensions and the URDF supplies the mounting geometry. The wheel equations follow `diff_drive.py`. The MATLAB interface uses body forward speed and yaw rate. In world coordinates the axle velocity is `[v*cos(yaw), v*sin(yaw)]`.

The SDFs specify a 10 m road segment, 0.40 m between lane stripes, and 0.020 m-wide black tape. Task 2 has 0.20 m cubes centered at (4, −0.20) m and (8, +0.20) m. Positive y is left when facing +x. Spawn x, y and yaw come from the launch file. The MATLAB model uses a 0.01 s step in place of Gazebo's 0.001 s physics step.

## Rear axle and scoring conventions

The drive wheels move from the original chassis-center station to the original rear-caster station, 0.08 m behind the chassis center. The rear caster is removed and the front caster remains at its original chassis mounting station. In the MATLAB axle frame the chassis center is at x = +0.08 m and the front caster is at x = +0.16 m. Pose is the world position and heading of the rear axle, with axle height equal to the drive-wheel radius. The launch x and y values initialize this axle. To recover the world chassis center, add `0.08*[cos(yaw), sin(yaw)]` to the axle position. Finish is the forward crossing of axle x = 10 m.

The evaluator uses the oriented chassis and drive-wheel rectangles and the caster disk for obstacle collision and lateral road departure. The two outer marking centerlines define the road boundaries, with open ends. Tape contact uses the full-width ideal ground contact segment of each drive tire and the caster ground point. Tape events count new contacts per rolling element and stripe. A divider crossing requires the footprint to meet the finite center stripe and clear it on the opposite side. A touch followed by a retreat still counts as tape contact. Geometry is checked at each logged step, so a contact occurring entirely between samples can be missed. Finish time is linearly interpolated between bracketing axle samples. Elapsed time covers the full log.

For example, this propagates a one-second straight trace from the Task 1 spawn and scores it.

```matlab
cfg = amrConfig();
world = makeWorld(1, cfg);
poses = zeros(101, 3);
poses(1, :) = world.spawn;
wheels = inverseDrive([0.25, 0], cfg);
for k = 2:size(poses, 1)
    poses(k, :) = stepDrive(poses(k-1, :), wheels, cfg);
end
score = evaluateRun(poses, world, cfg);
plotWorld(world, cfg, poses(end, :));
```

## Phase 2 sensors and perception

Run `runPhase2Tests` in MATLAB R2024a. The batch output is in `phase2_test_results.txt`. Run `exportPhase2Examples` to recreate `phase2_task1_perception.png` and `phase2_task2_perception.png`. Each pairs the synthetic grayscale frame and detected scanline centers with the fitted centers in rear-axle ground coordinates.

| Files | Purpose |
|---|---|
| `cameraCalibration.m`, `cameraRays.m`, `renderCamera.m` | Square-pixel pinhole calibration and depth-ordered grayscale rendering of the floor, road, tape and obstacle faces |
| `simulateRange.m`, `detectObstacle.m` | Five-ray obstacle surface returns and measurement-only 1.5 m threshold |
| `sensorRotation.m`, `sensorBoxBounds.m`, `rayBoxDistance.m` | Shared mounting rotations and ray geometry for both simulated sensors |
| `simulateImu.m`, `simulateEncoders.m`, `sampleSensors.m` | Ideal yaw and yaw rate, joint angles and rates, and fixed-tick sampling |
| `detectLanes.m` | Image-only scanline detection with calibrated ground-plane projection and lane fits |
| `runPhase2Tests.m`, `exportPhase2Examples.m` | Automated checks and visual examples |

The centralized configuration adds ROS2 sensor poses, optics, range bounds and scanline settings with source paths. Mount positions relative to the rear axle are camera `[0.160, 0, 0.120]` m, range `[0.185, 0, 0.020]` m and IMU `[0.080, 0, 0.030]` m. This preserves their original chassis mounting points. The camera retains its 0.5236 rad pitch, 640 × 480 dimensions and 1.4 rad horizontal field of view. The range sensor uses five horizontal rays over 0.26 rad. Its valid band is 0.02–4.0 m, and valid returns are rounded to the nearest 0.01 m. Absent or invalid returns reduce to `Inf`.

`sampleSensors` takes a zero-based simulation tick and samples the IMU and encoders every 0.01 s, and the camera and range sensor every fifth tick, starting at tick zero. The camera's 20 Hz rate replaces the source's 30 Hz for this phase. Pass the returned `nextWheelAngles` into the next tick with the new plant pose. Encoder angles are continuous and unwrapped. Sensor readings are deterministic.

Call `detectLanes(sample.camera, cal, cfg.perception.lane)` when the frame is available and `detectObstacle(sample.range, cfg.perception.obstacleThreshold)` when the range measurement is available. Lane detection thresholds dark scanline runs, pairs neighboring markings and projects them through the calibrated camera onto a flat ground plane. It fits their centers in axle coordinates, uses the nominal lane width to screen projected pairs, and scores confidence by supporting row count. The current lane is the nearest fitted lane that plausibly contains the axle. Adjacent availability describes visible adjacent fits relative to that lane. Positive offset places the axle left of the fitted centerline at axle x = 0. Positive heading error means the fitted lane points left of the robot heading. Unavailable lanes return zero confidence and `NaN` offset and heading. The detector receives the image, calibration and scan settings.

## Phase 3 autonomous Task 1

Run `runTask1` for the centered demonstration and plots, or use `result = runTask1(0.05)` to run the +0.05 m plant-only spawn perturbation and inspect the returned traces. Run `runPhase3Tests` for automated validation. The MATLAB transcript is in `phase3_test_results.txt`. The centered and offset plots are `phase3_task1_centered.png` and `phase3_task1_offset.png`. Call `plotTask1(result)` to regenerate a figure.

- `updateOdometry.m` uses wheel velocities, relative IMU yaw, and midpoint integration at 50 Hz. It starts at `[0, 0, 0]` and saves the first valid IMU yaw as the heading reference. A stale encoder or IMU blocks motion authorization. The physics, IMU and encoders run at 100 Hz, and the camera, range sensor and controller at 20 Hz.
- `task1Controller.m` uses the ROS2 steering gains and quadratic speed taper. The taper clearance accounts for the full 0.180 m width and the source's 0.020 m margin. Steering combines camera lateral offset with the difference between a low-pass-filtered camera lane direction and current estimated IMU yaw. The drive command is slew-limited at 100 Hz before ideal wheel actuation.
- `runTask1.m` keeps the physical spawn and path in the simulation harness. It passes only sensor data and local estimates, time, calibration and narrow settings structs into the autonomy modules. `scoreTask1.m` and `plotTask1.m` use truth offline and never feed it back into the run.
- The stop target is 9.85 m of local progress along the direction first seen by the camera. A fresh frame with lane loss can trigger the finish segment only in the last 0.85 m, after recent evidence that the visible lane has shortened and the last measured offset and estimated heading allow continuation. It freezes the last filtered lane direction and runs at 0.20 m/s for up to 4.5 s. Unexpected lane loss, stale essential inputs, and the 60 s timeout command an immediate forward stop and slew yaw rate to zero.
- The independent evaluator interpolates the actual rear-axle crossing of world x = 10 m. The local target uses the nominal 0.15 m start reference from the configuration. Localization error is evaluated at odometry update times after aligning truth to its starting frame offline.

`amrConfig.m` records the ROS2 sources and the Phase 3 filter, freshness and finish settings. Earlier phase model, perception and sensor functions are reused directly.

## Phase 4 autonomous Task 2

Run `runTask2` for the nominal two-obstacle course and its plots. Use `result = runTask2()` for the traces and evaluator output, or `runPhase4Tests` to exercise the nominal, relocated-obstacle, clear and blocked courses. The recorded MATLAB output is in `phase4_test_results.txt`, and `phase4_task2.png` shows the nominal trajectory, range, lane targets, maneuver tracking and velocity.

- `simulateLaneTask.m` shares the existing plant, sensor schedule, odometry and drive command conditioning between both tasks. Task 2 uses the Task 1 camera/IMU lane follower and local-displacement finish logic between maneuvers.
- `updateTask2Mission.m` starts in the right lane and evaluates the forward range and adjacent camera confidence. Each request stays latched through pending, active and cooldown states. It can rearm after three distinct consecutive clear measurements and 2.2 m of estimated displacement from the request. The robot holds forward motion at zero when it detects a blockage without a confident adjacent lane. Stale camera, motion or range data and near-field range trigger a stop.
- `task2Controller.m`, `avoidanceReference.m` and `quinticBlend.m` generate and track a signed quintic approach, constant lateral clearance, and quintic settle in an estimated local lane frame. The controller measures the destination shift with the adjacent camera fit. New Phase 4 tuning was chosen for the MATLAB robot. The maneuver uses 1.35 m for approach, 0.50 m for hold, 0.90 m for settle, 0.32 m nominal clearance shift, and 0.22 m/s. The mission retains the specified 1.5 m threshold.
- `scoreTask2.m` uses the shared offline evaluator. It reports center-divider crossings and divider tape contacts separately from outer tape contacts, boundaries and collisions. Plotting and evaluation use world geometry after the simulation. The mission and controller receive sensor data, local odometry and settings.

## Interactive 3D playback

Run `animateTask1` or `animateTask2`. The existing autonomous runner completes first, then opens a viewer and starts playback. The viewer shows an orbitable 3D course, a robot-following view, a top-down overview, and the grayscale camera frames received by perception. Drag in the perspective view to rotate and use the mouse wheel or its axes toolbar to zoom. Use **Play/Pause**, **Restart**, the timeline, and the playback speed menu to review the run.

The solids use the configured floor, tape, obstacles, chassis, rear wheels, and caster dimensions. The sensor markers indicate the configured mounts and their pointing directions. The start and finish references are display overlays. Solid orange rays show measured hits at the sampled surface intersections. Dotted rays show absent returns through the configured maximum range. The camera and range displays hold their most recent samples while the chassis pose and wheel angles advance through the recorded physics ticks.

`runVisualizationTests` checks the viewers, playback controls, and sensor displays against the autonomous runs. Its transcript is in `visualization_test_results.txt`, and the two screenshots are `task1_playback_3d.png` and `task2_playback_3d.png`. The recorded data are optional and graphics run after the numerical simulation, so orbiting, seeking, pausing or adjusting the playback rate cannot change an autonomous run.

## Phase 4.5 baseline

`amrConfig.m` sets the autonomous finish target to 9.85 m for both tasks using the configured nominal starting reference. The evaluator retains the original interpolation for the time of the actual axle crossing at x = 10 m. The final regression transcript is in `phase4_5_test_results.txt`.

Task 2 reports the shortest planar distance from the oriented chassis, drive wheels or caster footprint to an obstacle, sampled at each 0.01 s step. Overlap or contact gives zero clearance, and an obstacle-free course gives `Inf`. Lane-keeping RMSE compares the rear axle with the last settled lane center outside active maneuvers. Localization errors use the same offline local-frame comparison as Task 1. The safety checks cover every divider-contact sample and require an active maneuver backed by an obstacle-driven request. The lateral footprint must fit between the inside tape edges of the right lane at the interpolated crossing and at rest.

## Phase 5 local results

Run `animateTask1` or `animateTask2` for a complete one-run demonstration. Run `a=runTask1()` or `b=runTask2()` for numeric outputs.
Selected speeds 0.30 and 0.25 m/s. Combined crossing time 70.6255 s. See Phase5_Report.md, evidence/speed_trials.csv and the transcripts. The original baseline archive is evidence/original_phase45.zip.
