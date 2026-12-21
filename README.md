# Autonomous lane robot — ROS 2 simulation

Two rear driven wheels and a front caster follow camera-detected tape. Task 1 is a 10 m single lane; Task 2 starts right and changes left/right when the forward range sensor detects each obstacle. This local upgrade is awaiting independent final runtime review and Ahmed acceptance; no hardware validation is implied.

## Start

Use Ubuntu 24.04 / WSL Ubuntu-24.04, ROS 2 Jazzy and Gazebo Harmonic. From the repository:

```bash
bash start.sh                         # task menu
bash start.sh task:=1                  # Gazebo + camera + RViz
bash start.sh task:=2 camera:=false rviz:=false
bash start.sh task:=2 headless:=true noisy:=true seed:=21
```

GUI mode opens the existing camera stream in rqt_image_view and the existing RViz configuration by default. Use `camera:=false` or `rviz:=false` independently. `headless:=true` suppresses Gazebo GUI and both viewers, even if viewer switches are true. The camera perception algorithm and image bridge are unchanged.

The script sources ROS, checks installed dependencies, incrementally builds a Linux workspace and starts the existing `gazebo/sim.launch.py`. Ctrl+C stops ROS launch and its children. `AUTONOMOUS_WS` selects a build directory; its `src` must point to this repository's src. No dependencies are silently installed. Initial setup after installing ROS/Gazebo:

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-cv-bridge ros-jazzy-rqt-image-view ros-jazzy-rviz2
# Run rosdep init once if not already initialized, then:
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

For an already sourced workspace, `ros2 launch gazebo sim.launch.py task:=2 headless:=true noisy:=false` remains available. No alternate simulator launcher is needed.

## What the blocks do

Gazebo wheel/IMU signals → seeded measurement adapter → localization → estimated odometry → controller and mission. Camera images → unchanged lane algorithm → lateral/heading corrections. Narrow multi-ray range → obstacle detection → target lane → smooth avoidance path → wheel commands. `evaluation/ground_truth` is reserved for evaluation; neither navigation consumer subscribes to it or truth TF. The separate actual/estimated TF models support visualization.

`joint_states` is sampled at 50 Hz. The estimator navigation state is x, y, yaw and yaw rate, with a fifth internal held-speed nuisance variable to carry speed uncertainty between encoder events. Midpoint differential-drive prediction uses v=r(wR+wL)/2 and wheel yaw rate r(wR-wL)/track. Wheel differential rate and gyro z each correct yaw rate; Joseph covariance updates and prediction cross terms propagate uncertainty into position/heading. At startup the robot stays stopped for 50 gyro samples to estimate stationary rate bias. MPU6050-style gyro does not supply absolute yaw. Starting placement is the declared spawn (.15,0,0) or (.15,-.20,0), never initialized from truth.

A 30 ms timestamp reorder window handles asynchronous measurements. Duplicate/out-of-order samples are rejected per stream, equal timestamps from different sensors are accepted, and late measurements beyond the window can be discarded. Timer callbacks drain queued events once and publish; they do not repeatedly fuse cached measurements. Stale wheel/gyro data withholds odometry. A >.5 s unobserved gap latches localization invalid until actual clock reset/restart; it never teleports the robot back to spawn.

Speed uses estimated wheel speed for a bounded proportional trim around a .25 m/s reference. Ideal Gazebo joint-velocity actuators represent an inner wheel-speed loop, not identified motor electrical dynamics. Steering follows camera errors and estimated relative pose during maneuvers. A lane change completes after minimum path distance plus lateral error <=.025 m and heading error <=.06 rad for five control samples. Failure, unavailable/stale sensors or blocked/no-adjacent-lane conditions stop motion. Finish latches zero after estimated rear tire crosses x=10 m (axle x>=10.0435 m), with two settled switches required for Task 2. Tape visuals extend to 11 m to preserve camera visibility through finish; the finish remains 10 m.

## Geometry and uncertainty

`src/description/config/robot_params.yaml` owns model geometry; controller/estimator wheel geometry is mirrored in `src/gazebo/config/sim_params.yaml`. CAD screenshot dimensions are .23842 m chassis/wheel length × .20680 m outer width, height reference .11457 m. Image-scaled estimates: wheel radius .0435 m, tire width .030 m, track .177 m, front caster .172 m ahead of axle, chassis front .196 m. A tentative 69 mm narrow solid bracket is included conservatively; optical field of view has no collision body. Masses, COM and sensor mounts remain estimates. Verify CAD and hardware before deployment.

`noisy:=false` uses ideal measurements. `noisy:=true` quantizes cumulative wheel angles at conditional effective 453.2 CPR, applies left/right calibration scales 1.005/.995, gyro white noise sigma .001 rad/s and per-run bias sigma .003 rad/s. Range is an approximate VL53L0X-like cone: 25 degrees, .05–1.2 m, 20 Hz, sigma=max(.01 m,.04×range), 1 mm quantization and 3% invalids. Invalid NaN is distinct from clear +inf. The avoidance path uses .75 m approach, 1.5 m pass and 2.1 m total, rather than assuming the old longer-range sensor.

These are reproducible simulation scenarios, not hardware calibration. Quantization and fixed calibration/bias violate the nominal independent Gaussian assumptions; covariance is approximate and global position/yaw drift is unbounded without an absolute reference. Stationary calibration reduces constant initial gyro bias; residual noise and drift remain. No claim of statistical consistency or universal fusion improvement is made. CPR depends on unverified encoder mounting/edge convention. Camera optics are provisional; its perception algorithm is retained. Source details and assumptions: sibling `Simulation upgrade 21 Dec/robot-reference.md`, `uncertainty-recommendation.md`, and `implementation-contract.md`.

## Reproduce checks

After sourcing the built overlay:

```bash
python3 -m pytest -q src/kinematics/test/test_diff_drive.py src/localization/test/test_imu_utils.py src/localization/test/test_planar_filter.py src/localization/test/test_event_timeline.py src/control/test/test_lane_change_logic.py src/perception/test/test_perception_algorithms.py
python3 scripts/evaluate_simulation.py --task 2 --noisy true --seed 21 --output /tmp/autonomous-results
python3 scripts/summarize_run.py /tmp/autonomous-results/task2-true-21-samples.jsonl
```

The evaluator logs truth, estimates, noisy sensors, camera-derived lane information, commands and mission events; runs are bounded and process groups shut down afterward. Offline metrics compare fused and wheel-only estimates on identical samples, full rotated conservative envelope/tape clearance and obstacle separating-axis gaps. Tire tape-entry counts use the conservative full projected wheel, not a measured contact patch or official scoring. Negative envelope gaps require investigation; positive gaps prove conservative separation at sampled times. Exact local results, attempted failures and remaining checks live beside the project in `Simulation upgrade 21 Dec/implementation-results.md`.
