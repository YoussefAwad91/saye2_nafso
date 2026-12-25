# MATLAB AMR verification

Local MATLAB 24.2.0.2833386 (R2024b) Update 4 (PCWIN64). All 31 phase groups, two integrated playback checks and the clean-copy comparison passed.

| Requirement | Source / check | Result |
|---|---|---|
| Rear-wheel geometry and width | robotGeometry, runPhase1Tests | PASS, 0.180 m |
| Both roads and four sensors | makeWorld, sampleSensors, runPhase1Tests, runPhase2Tests | PASS |
| Lane perception, odometry and control | detectLanes, updateOdometry, task1Controller, runPhase3Tests | PASS, Task 1 crossing 33.2417 s and stop 33.300 s |
| Sensor-triggered obstacle avoidance | updateTask2Mission, task2Controller, runPhase4Tests | PASS, Task 2 crossing 37.3838 s and stop 37.400 s |
| Footprint and lane integrity | evaluateRun, scoreTask2 | PASS, 0.129008 m gap, 6 divider contacts, 0 unauthorized samples, right lane at crossing and rest |
| Motion and tracking | runPhase3Tests, runPhase4Tests | PASS, settled Task 2 lateral RMSE 0.001751 m, max yaw 0.2527 rad/s, max yaw acceleration 0.8000 rad/s^2 |
| Trace, overlays, paths and playback | runVisualizationTests | PASS, recording enabled and disabled match exactly |
| Standalone copy | Clean MATLAB path and comparison of both runs | PASS in C:\Users\Nada Morgan\AppData\Local\Temp\tp3133ea6b_e41d_435a_b10d_bdca4e7d135e |

Selected 0.30 m/s cruise and 0.25 m/s avoidance. Combined time 70.6255 s. Improvement over the reproduced baseline 15.232 percent. See evidence/speed_trials.csv for all trials and rejection reasons.

Verdict: PASS WITH DOCUMENTED LIMITATIONS on the release printed above. Simulation uses ideal sensors and wheel actuation. Contacts are checked every 10 ms. Divider authorization is a modeling convention. Physical runs and ranking are outside this MATLAB assessment.

## Speed trials

Times below are interpolated rear-axle crossings of x = 10 m. The stop times are listed separately in the CSV.

| Trial | Cruise / avoidance (m/s) | Task 1 (s) | Task 2 (s) | Combined (s) | Minimum gap (cm) | Nominal | Robustness |
|---|---|---:|---:|---:|---:|---|---|
| 0 | 0.25 / 0.22 | 39.8875 | 43.4285 | 83.3160 | 12.908 | Passed | Not tested |
| 1 | 0.30 / 0.22 | 33.2417 | 40.4654 | 73.7070 | 12.907 | Passed | Not tested |
| 2 | 0.30 / 0.25 | 33.2417 | 37.3838 | 70.6255 | 12.901 | Passed | Passed |

With the selected setting, Task 2 lane-keeping RMSE changed from 1.675 to 1.751 mm. Peak yaw rate changed from 0.2223 to 0.2527 rad/s. Position RMSE changed from 0.229 to 0.401 mm. The configured minimum gap was 5 cm.

## Source and scoring audit

The assignment specifies 40 cm lanes, 10 m tracks, rear-wheel drive, camera-based lane detection and sensor-triggered lane changes. The MATLAB simulation is the optional component described in §5.7 of the course brief. The official physical tape-penalty rule in §7.2 does not explicitly exempt divider contacts. The package therefore preserves the raw event count as well as the count outside authorized maneuvers.

The supplied ROS2 snapshot contains 85 files and matches its supplied ZIP byte for byte. It has no Git metadata for a working-tree status check. The 64-file MATLAB handoff also matches its supplied ZIP. Wheel radius (35 mm), track (160 mm), wheel width (20 mm) and chassis dimensions (200 × 120 × 50 mm) agree with the ROS2 robot description. The MATLAB model shifts the drive axle rearward by 80 mm and preserves the chassis-relative sensor mounts. Its contact evaluator uses a 10 ms step.

In `simulateLaneTask.m`, the plant pose and world feed simulated sensors. The camera and range measurements feed `detectLanes.m` and `detectObstacle.m`. The estimator in `updateOdometry.m` starts at local [0,0,0] and integrates encoder speed and IMU heading. The controllers receive these estimates and detections. In `updateTask2Mission.m`, a detected obstacle and a sufficiently confident adjacent lane authorize a change. Clearance of the obstacle and odometric travel rearm the detector. The controllers receive no obstacle coordinates or evaluator output.

`evaluateRun.m` times the first forward rear-axle crossing by interpolation. Its clearance uses the full planar footprint. `scoreTask2.m` reconstructs authorization from detected requests and active maneuver intervals. It checks the right-lane footprint at crossing and at rest. The 3D playback and the two evidence figures use recorded samples. The localization overlay places truth and estimate in the same start-relative frame.

The speed trials change only the cruise and avoidance speed settings. The Phase 3 controller test uses the configured speed in its analytical yaw expectation. Phase 4 checks a 5 cm clearance floor. The viewer test compares the complete non-playback outputs of each run with recording on and off, verifies overlay coordinates against detections and the estimator trace, and checks controls and transforms.

## Evidence

The `evidence` folder holds the baseline, selection, regression and portability transcripts, speed comparison, full trial traces and six current figures. The root-level Phase 1–4.5 logs and images include historical handoff material. `original_phase45.zip` inside `evidence` preserves the unmodified handoff.

## Checks that distinguish sensor-driven behavior

| Test on selected settings | Measured behavior |
|---|---|
| Nominal obstacles | Changes requested at axle x = 2.220 and 6.218 m, at sensor ranges 1.50 and 1.50 m. |
| Obstacles moved by +0.35 and −0.35 m | Requests moved to x = 2.565 and 5.873 m, at sensor ranges 1.50 and 1.49 m. |
| Clear road | No-obstacle course finished in 33.242 s with zero switches. |
| Unavailable adjacent lane | Blocked adjacent lane stopped at t=6.90 s, axle x=2.220 m, range 1.50 m. |

The standalone check ran in a second local MATLAB R2024b desktop. It reset the MATLAB path, inspected dependencies and reproduced the complete saved numeric outputs of both tasks from a temporary copy.

After separating the two divider-count labels for readability, both viewers were verified again from an isolated copy of the final source. The transcript is in `evidence/viewers_final.log`.
