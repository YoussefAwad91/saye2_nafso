# MCT443s autonomous mobile robot — COMPLETE HANDOFF TO NEW CODEX SESSION
## Mission: finish Phase 5 and independently verify the final MATLAB bonus simulation

**Status at handoff:** Phase 4.5 reported complete on MATLAB R2024a. Do not start over. Do not implement a second simulation. Read and audit the current project, preserve the working baseline, then finish the narrowly specified Phase 5. All work must remain standalone and sensor-driven.

### Evidence policy (read first)

- Official requirements are from the six-page *MCT443s Design of Autonomous Systems Project v1.0.pdf*, summarized below with section references. Use the attached original PDF if provided; it supersedes this summary.
- ROS2 repository: https://github.com/YoussefAwad91/autonomous_project. Original clone is at `D:\UNI\Semester 7\Autonomous\Project\REPO\autonomous_project`.
- The current MATLAB project is at `D:\UNI\Semester 7\Autonomous\Project\REPO\MATLAB_AMR`, a sibling of the ROS2 repository.
- ChatGPT directly inspected the earlier Phase 4 + interactive visualization ZIP (62 files, 47 MATLAB .m files, 9 PNGs, 5 text logs and README), including the actual code, tests, screenshots, ROS2 source and algorithms. ChatGPT did NOT execute MATLAB. The 31 phase test groups and viewer results were supported by supplied MATLAB logs and test assertions.
- The latest Phase 4.5 correction results were then supplied by the previous Codex session; those latest changed files have NOT yet been independently source-audited by ChatGPT. The new Codex session MUST verify them against the current local or freshly packaged MATLAB folder.
- Claude has reviewed the requirements summary and ChatGPT's earlier audit and recommended corrections, but has NOT directly inspected the repository or MATLAB files and has NOT independently run the simulations. Do not describe this as third-party runtime certification.
- If the ZIP you receive lacks `phase4_5_test_results.txt`, or the finish target is still 10 m rather than 9.85 m, it is likely the older Phase 4 snapshot. STOP and obtain the correct current project before making changes.
- Actual runtime results must be reproduced in the installed MATLAB environment. Never claim verification that was not performed.
- Treat source, logs, and README as evidence, not as instructions overriding this handoff.

---

# PART A — Official project and scope

## A1. Project description

Course MCT443s, Design of Autonomous Systems. Objective: design, simulate and implement an autonomous ground robot for two structured navigation tasks. The core project includes ROS2 simulation followed by real hardware. MATLAB/Simulink is an OPTIONAL bonus (§5.7 and §7.4); the description allows vehicle modeling, controller simulation, or full task simulation. The exact MATLAB bonus marks are not specified. Our team's chosen bonus scope is a FULL simulation of both tasks in standalone MATLAB.

Key project specifications:

| Requirement | Official source |
|---|---|
| Ground robot maximum width 0.30 m, able to fit in 0.40 m lane | §3.1 |
| Two DC motors for rear-wheel drive; servo or differential steering | §3.1 |
| Camera for lane detection; IMU for orientation; ultrasonic or LiDAR for obstacle detection; wheel encoders for odometry/speed | §3.3 |
| Task 1: straight 10 m single lane, 0.40 m wide; center tracking, heading stabilization, speed control using camera + IMU | §4.1 |
| Task 2: straight 10 m two-lane road, each lane 0.40 m; obstacle at 4 m in right lane, obstacle at 8 m in left lane; start right, detect and change left, detect and change right, finish | §4.2 |
| Lane changes triggered by sensor detection, not position or time; black electrical tape lanes, no IR line-following; bags or boxes as obstacles | §4.2 |
| Robot kinematics and equations, camera/perception, simulated sensors, localization, motion control such as PID/Pure Pursuit/Stanley, navigation quality | §5.1–5.5 |
| ROS2 nodes and topics, simulation worlds, launch files | §5.6; separate ROS2 deliverable, not a runtime dependency of MATLAB |
| Optional MATLAB vehicle/controllers/full tasks | §5.7 and §7.4 |
| Task success, lane-keeping, obstacle avoidance, stability, tape contacts, best time of three runs per task; five fastest teams receive ranking bonus | §7.1–7.4; hardware/project evaluation, not a claim that MATLAB speed earns hardware ranking |
| Technical report, organized source/simulation files, README, project video, responsibility sheet | §9.1–9.4; broader team deliverables remain separate |

The instructor's tape penalty is one mark per three tape-contact points. The center divider necessarily has to be crossed to perform Task 2. The agreed MATLAB convention distinguishes authorized divider contacts during active lane changes from unauthorized touches and outer-boundary violations. Preserve raw contact counts and state the convention; actual instructor interpretation is not independently confirmed.

## A2. Non-negotiable MATLAB requirements

- MATLAB R2024a on Windows. Prefer BASE MATLAB only; no Simulink, ROS Toolbox, external simulation engine, ROS runtime, topics, bags or ROS-recorded data.
- Reuse the existing ROS2 engineering approach where suitable; do not build an independent unrelated car.
- MATLAB creates its own world, plant, synthetic camera frames, range measurements, IMU and encoder readings.
- True pose and world geometry only inside physics, sensor synthesis, offline evaluator and visualization. The controller, perception, localization and mission decision must receive measurements, derived estimates, and narrow permitted parameters only. No known obstacle positions, absolute true lane centers, true pose, scripted path or timed/position-based switching.
- Known nominal track length, lane width, robot geometry, calibration, nominal start reference are allowed design priors; local odometry is initialized independently of true world position.
- Ground-plane camera lane direction and offset (not raw pixel slopes).
- Both tasks must reach the actual track finish, including when finite tape leaves the camera's view.
- No modifications, commits, pushes or other changes to original ROS2 repository. All Phase 5 work is in MATLAB_AMR or separate copy used for independent verification.
- Do not invent hardware data or imply ideal-model simulation times demonstrate real motor capability.

---

# PART B — ROS2 implementation and why we adapted it

## B1. Relevant original sources

All paths relative to ROS2 root. Source is for comparison only; MATLAB does not read it at run time.

| Package | Important files |
|---|---|
| description | src/description/config/robot_params.yaml; src/description/urdf/robot.urdf.xacro |
| gazebo | src/gazebo/worlds/task1_lane.sdf and task2_two_lane.sdf; src/gazebo/launch/sim.launch.py; src/gazebo/config/sim_params.yaml and bridge.yaml; src/gazebo/scripts/scan_to_range.py and wheel_command_bridge.py |
| kinematics | src/kinematics/kinematics/diff_drive.py; diff_drive_controller_node.py |
| perception | src/perception/perception/lane_detector_node.py; obstacle_detector_node.py |
| localization | src/localization/localization/localization_node.py; imu_utils.py |
| control | src/control/control/lane_controller_node.py; mission_manager_node.py; mission_logic.py; trajectory.py |
| interfaces | src/interfaces/msg/LaneInfo.msg; ObstacleInfo.msg |
| bringup | src/bringup/config/params.yaml (hardware defaults, NOT simulation values) |

ROS2 Jazzy + Gazebo Harmonic, Python/OpenCV/NumPy. Actual launch `ros2 launch gazebo sim.launch.py task:=1` or `task:=2`. Gazebo uses separate JointController plugins, camera, narrow GPU LiDAR, IMU, JointStatePublisher, and truth OdometryPublisher. Original lane and mission nodes subscribe to truth odom while encoder/IMU estimator publishes localization/odom used by inverse kinematics. This was a verified source-level autonomy defect. Hardware node files in the reviewed archive were stubs; that archive was a static snapshot, not a verified hardware run.

Original perception detects dark contiguous scanline runs, pairs neighboring markings and uses pixel scaling/heading. Original range adapter reduces 5 rays to nearest valid measurement; detection threshold 1.5 m. Original mission toggles only on range detection plus adjacent camera confidence, latches each obstacle and rearms after 3 clear samples, 2.2 m displacement and lane-change completion. Original Stanley-like follower uses lateral and heading feedback plus speed taper and angular saturation/slew; lane-change trajectory has 3 phases (quintic shift, clearance hold, quintic settle). This is NOT one continuous single quintic for the whole maneuver, and NOT a pure PID.

## B2. Original vs MATLAB parameters

All MATLAB values before Phase 5 must be verified against the freshly supplied amrConfig.m. Source-inspected values below refer to Phase 4 unless a later reported change is labeled.

| Parameter | ROS2 | MATLAB baseline |
|---|---:|---:|
| Chassis L × W × H | 0.20 × 0.12 × 0.05 m | same |
| Wheel radius and thickness | 0.035 m, 0.020 m | same |
| Wheel center track / total width | 0.160 / 0.180 m | same |
| Drive axle | center of chassis | rear, 0.08 m behind chassis center; original rear caster removed |
| Front caster radius | 0.015 m | same, x=0.16 in rear axle frame |
| Chassis center | origin x=0 | x=0.08 in rear axle frame |
| Floor size/center | 14×4×0.1 m, (5,0,-0.05) | same |
| Tape | 10 m long, 0.02 m wide, 0.002 m high | same |
| Lane center y | Task1 0; Task2 right −0.20, left +0.20 | same |
| Tape center y | Task1 ±0.20; Task2 −0.40,0,+0.40 | same |
| Obstacles | (4,−0.20,0.10),(8,+0.20,0.10); 0.20 m cubes | same |
| Initial axle x,y,heading | .15,0 or −.20,0 | same nominal reference, rear axle |
| Physics | .001 s | .01 s, exact constant-wheel-rate integration |
| Camera position in axle frame | (.08,0,.12) | (.16,0,.12), same mounting relative to chassis |
| Camera pitch / resolution / horizontal FOV | .5236 rad down / 640×480 / 1.4 rad | same, grayscale synthetic pinhole |
| Camera clip | .05–10 m | same |
| Camera sample rate | 30 Hz | 20 Hz |
| IMU position/rate | (0,0,.03),100 Hz | (.08,0,.03),100 Hz |
| Range position/rate | (.105,0,.02),20 Hz | (.185,0,.02),20 Hz |
| Range beam / limits/resolution | 5 rays across .26 rad, .02–4 m, .01 m | same |
| Encoder rate | not specified | 100 Hz |
| Localization | 50 Hz | 50 Hz, local relative IMU yaw |
| Controller | 20 Hz | 20 Hz; 100 Hz slew |
| Cruise speed | .25 m/s | .25 m/s corrected baseline |
| Detection threshold | 1.5 m | 1.5 m |
| Lane lateral/heading gain | 2.5 / 1.5 | same (offset sign adapted) |
| Normal yaw-rate cap / angular acceleration | .15 rad/s / .8 rad/s² | same |
| Min lane speed ratio | .8 | .8 |
| Width used for normal speed taper | .12 body | .18 wheel span |
| Max center offset with margin | .12 m | .09 m from .40/2−.18/2−.02 |
| Adjacent confidence | .1 | .25 |
| Clear samples/rearm distance | 3 / 2.2 m | same |
| Avoidance cruise | .25 | .22 m/s |
| Avoidance shift / approach | .30 / 1.30 m | .32 / 1.35 m |
| Hold segment length | .70 m (1.30–2.00) | .50 m |
| Settle segment length | .80 m | .90 m |
| Total change | 2.80 m | 2.75 m |
| Avoidance lateral / heading / settle heading gain | 2.5 / 8 / 2.5 | 3 / 5.5 / 2 |
| Avoidance yaw-rate max | .30 rad/s | .27 rad/s |
| Heading gain fade | final 40% of settle | 50% of settle |
| Finish | no explicit source controller stop | bounded last-camera-direction + IMU estimated finish segment |
| Local finish distance | not found | 9.85 m AFTER Phase 4.5 (earlier 10 m) |
| Motor dynamics, noise | not explicitly characterized | ideal kinematics; deterministic ideal sensors, ray quantization only |

These are documented adaptations. Preserve source-provenance comments and do not silently overwrite tuning.

## B3. Key equations and semantics

- With wheel radius r=.035 and track b=.16: v=r(ωR+ωL)/2; Ω=r(ωR−ωL)/b. Inverse ωL=(v−bΩ/2)/r, ωR=(v+bΩ/2)/r. World derivative = [v cosθ,v sinθ,Ω]. stepDrive uses exact constant-wheel-rate integration via midpoint heading and sin(halfTurn)/halfTurn.
- Image: pinhole focal length f=W/(2tan(HFOV/2)) ≈379.917 px. Actual camera render uses ray intersections with floor/tape/box surfaces and depth occlusion. Sensor images are grayscale uint8. Lane detection thresholds pixels, finds paired stripes, back-projects their features to ground plane and fits y=a x+c. MATLAB lateral offset is −c (positive means rear axle LEFT of fitted lane at x=0), heading atan(a). This sign is opposite the ROS2 lateral-offset convention, so controller uses atan2(−Kl e,v). Lane detector receives image, calibration and lane settings only.
- Range: five rays at yaw plus [-.13,...,+.13] rad, minimum valid surface return rounded to .01 m; inf when no return. Threshold decision valid && range≤1.5 m.
- Odometry: local [0,0,0], first valid IMU yaw sets reference, wheel-derived translation and midpoint integration. IMU yaw relative to initial yaw, no true position. This is not EKF.
- Lane direction estimate filtered from camera heading + estimated yaw (time constant .25 s), compared against current IMU-based local yaw. Normal v=.25[1−(1−.8)min(|e|/maxOffset,1)^2]; Ωtarget=v[Kh headingError+atan2(−Kl e,v)] bounded .15; 100 Hz slew limit .8 rad/s².
- Avoidance uses local estimated coordinates (s,q) projected onto start-of-maneuver lane axes. B(u)=6u⁵−15u⁴+10u³ clipped to [0,1]. Reference shift C=sign(D)*.32 m, approach C B(s/1.35), hold C until s=1.85, settle C+(D−C)B((s−1.85)/.90). D is camera-measured desired adjacent lane shift, not known world center. Heading atan(dq/ds); heading slope derivative second/(1+slope²). Feedback + heading-slope feedforward, .22 m/s, .27 yaw cap.
- Mission states armed→pending→active→cooldown→armed. Adjacent lane confidence and range threshold gate switch. Cooldown requires 3 distinct clear samples, ≥2.2 estimated m, no active/pending change.
- Task1 and Task2 shared finish logic: limited continuation only after expected shortened tape visibility, in final .85 m estimated region, using last valid direction and IMU. Speed in finish segment = cruise×.8. Blind time budget 4.5 s, camera timeout .15 s, odom timeout .06 s, overall timeout 60 s. Nominal mission target 9.85 m post Phase4.5; must use nominal reference, not actual spawn feedback. Independent true rear axle crossing x=10 timed by interpolation; total stop time distinct.

---

# PART C — Implementation timeline and validation history

## C1. Five agreed development phases

Claude's initial review approved ROS2-derived standalone MATLAB approach WITH corrections. A later efficiency review reduced the work to five phases, avoiding Simulink, extensive optimizers, complicated motor dynamics, noisy sensor modeling and full ROS emulation. User explicitly requested optimization but agreed to modest targeted testing AFTER baseline works.

1. **World, model, evaluator**: differential-drive kinematics; rear-axle correction; both worlds; full oriented chassis and wheel geometry; finite tape contacts; outer boundaries; interpolated finish crossing; top-down plots. MATLAB R2024a; 10 test groups PASS per log. Width .180 m; straight max position error 7.55e-15 m; circle max 5.52e-15 m. Tests include collisions even if axle clear, tread/caster tape, two divider crossings vs partial retreat, open road ends, finish interpolation.
2. **Sensors and perception**: synthetic grayscale forward image (perspective, box occlusion); 5-ray range; IMU; encoders; scanline ground projection and lane fitting. Original mounts retained relative to chassis. 9 test groups PASS per log; max lateral error .004491 m (<.01), heading .000868 rad (<.03), range .002787 m (<.01). Calibration, pose variations, adjacency, absent tape, single stripe, occlusion, range validity, encoder and timing tests.
3. **Localization and Task 1**: local estimator plus filtered camera/IMU lane direction, Stanley-like control, bounded expected tape-end continuation. 5 groups PASS per log. Initial 0.05 m offset injected only into plant, estimator remains [0,0,0]. Curved odometry from two global origins validates local frame isolation. Nominal crossing 39.8875 s, unknown +.05 offset 40.0265 s, all clean. Offset lateral RMSE .010457 m, max .05; heading RMSE .029259 rad, max .115953; localization position RMSE .14 mm. Original nominal stop 40.65 s at x=10.1525, actual crossing 39.8875; distinguish them. Finish segment uses .20 m/s; theoretical constant speed bound (10−.15)/.25=39.4 s, NOT a reason to distrust interpolated timing because final speed is reduced.
4. **Task 2**: shared scheduler and follower, sensor-driven mission, three-phase trajectory with independent MATLAB tuning. 7 groups PASS per log. Nominal actual crossing 43.4285 s. Switches right→left→right, at axle x≈2.212 and 6.220 m, both caused by range=1.50 m. Moved obstacles (+.35 m, −.35 m) yielded switches 2.562 and 5.870 m; clear course zero switches; missing adjacent marking stops safely. Nominal and moved cases 2 divider crossings/6 divider tape contacts, zero collisions/outer contacts/violations. Peak yaw .2223 rad/s nominal, .8 rad/s² yaw acceleration.
4a. **Interactive visualization** (user requested before Phase 5): animateTask1 and animateTask2 run genuine MATLAB simulation once then interactive post-run playback of recorded truth pose/wheel angles and actual generated camera/range samples. Orbitable 3D scene, top-down, chase camera, raw onboard image, range-ray coloring, speed/state/time, pause/restart/seek/speed .25× to 8×. Geometry uses same world and robot config. Tests assert recording-enabled/disabled results identical, transforms and camera frames/rays match samples, playback works. Log confirms both viewers in base MATLAB, finish times 39.8875/43.4285 s unaffected. No live concurrent rendering required.
4b. **Independent review and Claude correction approval**: ChatGPT inspected code and screenshots. Verified ground-truth separation and sensor-based switching; found missing footprint clearance, Task2 localization/tracking metrics, raw divider timing/physical finish-lane checks, estimated stop overshoot, camera overlay/estimated path not in viewer. Claude approved WITH CORRECTIONS: correct evaluator/stop target FIRST, then tune speed only; no rebuild. Visualization can remain post-run playback. Reasonable minimum clearance proposed .05 m.
4.5. **Corrections reported by Codex (latest local folder)**: 9.85 m estimated target using nominal .15 start; both actual axle crossings at world x=10 and earlier times unchanged. Added clearance and metrics; all six divider contacts verified within authorized active maneuvers. Full footprint in right lane at crossing and rest. Regression 31 groups + both playback checks PASS. ROS2 working tree reported clean. Latest log `phase4_5_test_results.txt`. New session must independently inspect changed source and rerun.
5. **Remaining only**: targeted speed trials, final integration and evidence, independent verification. Do not redo phases 1–4.5.

## C2. Corrected Phase 4.5 baseline (reported, must reproduce)

| Metric | Value |
|---|---:|
| Task1 actual finish time | 39.8875 s |
| Task2 actual finish time | 43.4285 s |
| Combined actual finish times | 83.3160 s |
| Task2 minimum full-footprint obstacle clearance | .129081 m (12.9081 cm) |
| Task2 lane keeping RMSE outside active maneuvers | .001675 m |
| Task2 localization position RMSE / max | .229 / .300 mm |
| Task2 localization yaw RMSE / max | 8.73e-18 / 5.55e-17 rad |
| Task2 divider crossings / individual contacts | 2 / 6, all authorized |
| Task2 collisions, outer tape, road boundary violations | 0 / 0 / 0 |
| Task2 final true footprint | within right lane at crossing and stopped |
| Estimated target | 9.85 m |
| Regression | 31 phase groups, both playback checks |

Near-zero yaw/position errors are IDEAL SENSOR simulation results, not real-world sensor accuracy. Width .18 ≤ .30 m. No motor torque/electrical limits characterized, so faster kinematic simulation cannot certify real hardware speeds.

## C3. Exact existing architecture / files (verified older archive; new files may be present)

Use current folder inventory, not guesses; do not delete any current tests or recreate modules.

- `amrConfig.m`: one central parameter/provenance file.
- `makeWorld.m`, `robotGeometry.m`, `forwardDrive.m`, `inverseDrive.m`, `stepDrive.m`: world and plant.
- `cameraCalibration.m`, `cameraRays.m`, `renderCamera.m`, `sensorRotation.m`, `sensorBoxBounds.m`, `rayBoxDistance.m`: sensor geometry.
- `simulateRange.m`, `simulateImu.m`, `simulateEncoders.m`, `sampleSensors.m`: measurement generation/scheduler.
- `detectLanes.m`, `detectObstacle.m`: measurement-only perception.
- `updateOdometry.m`, `wrapYaw.m`: localization.
- `task1Controller.m`, `laneControlFault.m`, `task2Controller.m`, `updateTask2Mission.m`, `quinticBlend.m`, `avoidanceReference.m`: navigation.
- `simulateLaneTask.m`: shared fixed-step plant/sensor/estimator/controller loop. World truth remains in simulator. Optional playback records sensor data, wheel angles and state without changing commands.
- `evaluateRun.m`, `scoreTask1.m`, `scoreTask2.m`, `task1TruthInLocalFrame.m`: independent offline evaluation.
- `runTask1.m`, `runTask2.m`, `plotTask1.m`, `plotTask2.m`, `plotWorld.m`, `exportWorlds.m`, `exportPhase2Examples.m`: demos/plots.
- `animateTask1.m`, `animateTask2.m`, `buildLaneScene3D.m`, `lanePlaybackViewer.m`: interactive visual demonstrations.
- `runPhase1Tests.m`, `runPhase2Tests.m`, `runPhase3Tests.m`, `runPhase4Tests.m`, `runVisualizationTests.m`: existing executable tests. Preserve them; inspect Phase4.5 additions.
- `README.md`; `phase1_test_results.txt`, `phase2_test_results.txt`, `phase3_test_results.txt`, `phase4_test_results.txt`, `visualization_test_results.txt`, `phase4_5_test_results.txt` (latest required).
- Existing images: task1_world.png, task2_world.png, phase2_task1_perception.png, phase2_task2_perception.png, phase3_task1_centered.png, phase3_task1_offset.png, phase4_task2.png, task1_playback_3d.png, task2_playback_3d.png.

## C4. Previously found gaps and status

| Issue | Status |
|---|---|
| Ground-truth ROS2 odom routed to controller/mission | corrected in MATLAB, independently source checked Phase4 |
| Pixel-space heading | corrected via ground projection |
| Rear axle and full wheel span | corrected and source checked |
| IMU use in regular lane following | filtered lane direction plus local yaw; source checked |
| Finish tape disappears | bounded finish segment, tested |
| .15 m estimated stop overshoot | reported corrected at Phase4.5; inspect new code |
| Missing footprint clearance and Task2 estimation metrics | reported added in Phase4.5; inspect definitions |
| Missing explicit authorized-divider timing and actual final lane checks | reported added and passed Phase4.5; inspect tests |
| Viewer raw camera with no overlays | still to add minimal evidence in Phase5 |
| Viewer actual-only trail | actual vs estimated path evidence to add |
| Separate plotting and animation entry points | integrate without duplicating numerical run; optional in Claude review, user specifically wants complete demo |
| Hardcoded historical finish times in runVisualizationTests | update for new optimized configuration; preserve exact numerical equivalence assertion |
| Sampled collision evaluation can miss intersample contact | existing limitation, 10 ms step; verify speeds/clearance and document, do not invent continuous guarantee |
| Ideal sensors/actuators, unknown real motor performance | documented scope, no need to add dynamics/noise unless desired after essential work |
| Adjacent lane clear of all possible unseen obstacles | not guaranteed by narrow forward range; nominal scenario and missing-marking blocked test are covered, do not claim generalized obstacle-map safety |
| Physical real-time Gazebo-like viewer | post-run interactive playback sufficient; no new concurrent graphics engine |

---

# PART D — Phase 5 executable work order (MASTER IMPLEMENTATION INSTRUCTIONS)

## D0. Preflight: audit first, do not blindly trust history

- Locate current project, confirm it is Phase 4.5, list all files and evidence, read README, config, simulator, controller/mission, scores, tests, viewer and wrappers. Compare the changed Phase4.5 functions and results with Part C. Clarify any discrepancy or missing file, don't silently overwrite.
- Check MATLAB release (R2024a expected) and dependencies. MATLAB is installed on user's machine. If it cannot be run, state that and do not fabricate results.
- Preserve baseline source/config and results before editing. Use a copy or reversible change; do not overwrite historical logs. Avoid duplicate runtime implementations. Keep a baseline profile or config snapshot; config fields must be the only actual tuning points.
- Confirm ROS2 remains unchanged if accessible (git status read-only), no new external dependency. Never edit it.
- Reproduce nominal Task1 and Task2 with current configuration; verify updated metrics/9.85 target and the full finished geometry. If Phase4.5 results do not reproduce, isolate the error first. Do not immediately tune parameters.

## D1. Targeted optimization (maximum 2 speed experiments, not broad sweep)

| Candidate | Cruise speed | Avoidance speed |
|---|---:|---:|
| Corrected baseline | .25 m/s | .22 m/s |
| Trial 1 | .30 m/s | .22 m/s |
| Trial 2, ONLY if Trial 1 passes | .30 m/s | .25 m/s |

Run both nominal tasks per candidate. Do not tune dozens of gains or introduce a new trajectory/planner. Preserve all existing steering/angular limits (.15 normal, .27 avoidance, .8 rad/s²) initially. Do not raise physical limits without support. The theoretical yaw demand scales with speed; .25 avoidance may approach cap, so don't try .30 avoidance. Keep .05 m minimum full-footprint clearance as a proposed acceptance threshold. Select fastest combined actual finish time among feasible verified candidates, not shortest runtime. If neither faster setting works or passes robustness, revert to feasible baseline. If Trial1 fails, stop search by default rather than spending allowance (an intermediate .275 cruise only if user expressly wants it or a tiny targeted experiment is justified).

Feasibility gates:
- Both tasks actual crossing x=10, finite completion time, successful sensor-derived stop (no early stop).
- Task1 zero collisions, any tape contacts or road-boundary violations.
- Task2 two sensor-triggered switches right→left→right, actual footprint right at finish/rest, no collisions, outer tape contacts, unauthorized divider contact, boundary violations.
- Minimum footprint-to-obstacle clearance ≥.05 m (Task2 and moved feasible obstacle case).
- No violation of configured yaw/acceleration constraints; stable lane/heading and smooth trajectories. No obviously degraded tracking or unreliable finish; report tradeoffs (compare RMSE and max errors).
- No hidden ground-truth control, known obstacle input, scripted waypoint, time triggers, evaluator feedback.
- Keep same camera, sensor range and geometry. Sensor noise not needed for this bonus; report deterministic ideal model.

Save baseline/trial results (including failed trials) in a concise table. Include cruise/avoidance speed, Task1 and Task2 actual/combined times, clearance, lane/heading/position metrics where available, contact counts, pass/fail, reasons. Compute percent improvement relative to corrected baseline only for selected configuration. Do not hardcode measured times from historical logs. User's prior preference was substantial performance optimization, but Claude validated a lean plan and user explicitly chose phased efficient usage. Targeted speed comparison suffices.

## D2. Integrate final visualization and evidence without changing simulation

Keep the existing 3D playback as a genuine post-run record generated by the numerical simulator, not a decorative or ROS2 recording. It is sufficient for demo; live rendering is not necessary and must not change behavior. Existing orbitable 3D, robot-following, top-down, actual onboard grayscale camera, range rays, playback controls are already implemented. Geometry uses configured floor, 10 m tape, .40 m lanes and boxes, rear-wheel robot. Keep it.

Add minimum evidence:
- one camera figure showing actual scanline/ground-projected detected lane overlay and preferably lane confidence. Can use detectLanes on a genuine captured camera frame offline with same configuration, or log actual detections when frame is processed; no truth overlay posing as perception. Show both tasks if easy.
- actual vs estimated trajectory comparison for both tasks (estimated local pose transformed to world for display with initial reference ONLY in offline graphics/evaluation, clearly label).
- final pass/fail and metrics table. Task2 lane RMSE outside active maneuver, full footprint clearance, position/yaw error, authorized divider events. Keep existing plots instead of adding huge redundant dashboards.

User wants one complete demonstration command per task. Make `animateTask1` and `animateTask2` run the simulation once, display summary metrics, generate existing/required figures, and open the existing playback from THAT SAME result. Preserve function output signatures needed by runVisualizationTests; when called with outputs, avoid incidental plotting if needed for test harness. Do not invoke runTask1/runTask2 twice merely for plot or viewer. `runTask1` and `runTask2` remain working numeric entry points. No big GUI redesign. Record both tasks' screenshots or existing animation demo as evidence; no requirement to invent video files if playback is working. Verify overlay/estimated trace matches actual measurements and does not affect numerical run.

Important test pitfall: previous `runVisualizationTests.m` asserts historical times 39.8875,43.4285 to tolerance, and six contacts. Once config changes legitimately, do not keep fixed old-time tests as final criteria. Replace historical fixture assertions with comparison to current selected config's baseline run / correct numerical invariants, keeping **exact equality of non-playback outputs with playback recording enabled vs disabled** (isequaln or equivalent, not a weakened approximate test). Preserve 31 previous groups with meaningful assertions, adjust other config-specific expected values only when justified. Record modifications to tests and why they are not weakening validation.

## D3. Independent final audit and regression (blind review after implementation)

After finishing edits, act as an independent skeptical verifier. Do not merely repeat implementation claims. Start a clean MATLAB session and reproduce.

1. Inspect final source/data flow for direct or indirect world info: `simulateLaneTask -> sampleSensors -> perception/localization -> task1/2Controller -> inverseDrive -> stepDrive`. No true inputs in autonomy functions. Estimator local origin, moving obstacles affect readings; no global map, evalin/global/hidden access shortcuts. Evaluation and graphics downstream only. Check initial offset perturbation isn't passed to controller. Source inspect test assertions for actual meaningful gates.
2. Verify geometry and equations vs official requirements and original ROS2 values/provenance, including rear axle and sensor mounts; verify max overall width .18, rear wheel footprint, box positions, finite tape with physical thickness. Document exact new parameters and altered assumptions.
3. Verify score with full footprint, proper finish crossing by interpolation, raw divider contact per element/stripe, active interval authorization, actual final physical right-lane footprint at crossing and rest. Check clearance distance definition (full oriented geometry, not axle or center point). Don't equate 6 divider events to 6 prohibited tape touches. Inspect metrics definitions and units. Keep actual finish and stopping time separate.
4. Re-run nominal Task1 and Task2 selected configuration, plus previous offset-start, moved-obstacle, no-obstacle and blocked-adjacent cases. Verify no obstacle → no changes, relocated obstacle → relocated switch at detection, blocked → safe stop (intentional failure to finish). Review all metrics, not just console PASS. Check .05 m min clearance where appropriate and speed/yaw/acceleration bounds. Fail/restore baseline if selected candidate is not robust.
5. Execute all original test groups and updated visualization checks once after final edits. Commands from MATLAB_AMR:
   - runPhase1Tests
   - runPhase2Tests
   - runPhase3Tests
   - runPhase4Tests
   - Phase4.5 test entry point if present (inspect latest; otherwise existing groups cover it)
   - runVisualizationTests
   Record actual MATLAB transcript including version and dependencies. Verify regression suite truly passes; avoid rerunning all expensive groups for each optimization trial.
6. Verify standalone portability: copy final MATLAB_AMR into a TEMP folder outside original ROS2 workspace, run both numeric tasks and relevant viewer/test dependency check from copied location with clean MATLAB path, no ROS2 references available. Use actual local MATLAB runtime. Document exact test location and result. Do not modify original ROS2.
7. Verify final visualization from actual simulation, inspect saved screenshots/figures, verify same numerical trajectory and scoring with recording on/off. Check one-command demo entry points (including function outputs and headless paths).
8. Report any untested features, failures, limitations or ambiguities. Do not label ideal results as hardware accuracy; do not claim instructor approval. The simulation is optional bonus, not completion of whole team project.

## D4. Final deliverables (complete rather than extra features)

- Fully working MATLAB_AMR folder, all source, config, baseline and selected trial evidence, test code.
- Both one-command complete demos (animateTask1/animateTask2), numeric runTask1/runTask2.
- Actual measured final results, baseline vs candidate vs selected table with percentage improvements, failure reasons, selected settings.
- Existing figures + camera overlay, actual vs estimated path, summary. Preserve useful baseline screenshots.
- Final regression/independent validation log; standalone location test evidence; no fabricated results.
- Concise README: how to run, equations and architecture, parameter sources and changes from ROS2, assumptions and limitations; results.
- Short final requirements-compliance report with exact files, runtime evidence and unresolved issues. Provide a final verdict PASS / FAIL / PASS WITH DOCUMENTED LIMITATIONS.
- Confirm ROS2 working tree clean if accessible, otherwise state it was not touched and not verified.
- STOP when complete. Do not add extra optimizers, controllers, sensor noise, Simulink, new planners or hardware implementation.

# SHORT LAUNCH MESSAGE FOR THE NEW CODEX ACCOUNT

Read this entire handoff file and the current Phase 4.5 MATLAB_AMR folder. Compare against the official project description and ROS2 reference if accessible. Follow Part D exactly: verify the existing corrected baseline first, finish the limited Phase 5 optimization and integrated visualization, then conduct an independent source and runtime audit with the existing test suite and standalone-copy test. Preserve all working functionality and baseline evidence. Do not edit the ROS2 repository or start over. Use actual MATLAB R2024a execution and report honest measured results. If the project is an older snapshot or any necessary file is missing, report it before implementing.

