> Historical record from the incoming project. For current commands and changes see [README.md](README.md).

# Standalone MATLAB reproduction of origin/ahmed

Pinned reference `45129818e6532128f070200d9ea9789b6f00ed6e`. The source archive is in `reference`. Nada's original MATLAB entry points remain alongside the ROS2 reproduction. The original MATLAB project and ROS2 repository were left intact. A copy of this upgraded project before the dynamics changes is at `matlabBonus/saye2-4512981-before-dynamics`.

## Run in base MATLAB R2024a

```matlab
% Set Current Folder to the extracted project root.
r = runRos2Task(2,'Normal',21,'filter','plain');
r.metrics
r0 = runRos2Task(2,'Normal',21,'filter','plain',false,120,'kinematic');
[fig,r] = animateRos2Task(2,'Normal',21,'filter','plain');
verifyRos2Ports
addpath('validation'); testRollingPlant
runRos2Matrix
runRos2Matrix(21,1:2,{'Normal'},{'corridor'})
[matlabRuns,pairedRuns] = collectRos2Results;
```

Task can be `1` or `2`. Noise modes are `Clean`, `Normal`, `New noise`, and `Harsh`. Use `filter` or `wheels` for localization and `plain` or `corridor` for the floor. The sixth argument of `runRos2Task` captures the camera and range data shown in the existing viewer. The seventh sets the simulation timeout in seconds. Matrix cases are saved individually under `validation/improvement/runs` and can be resumed. Supply a fresh validation-relative folder as the fifth matrix argument to rerun cases from scratch. Python is only used to generate offline fixtures and reports.

## Source-supported plant changes

- `+rosamr/rollingProperties.m` reduces the chassis, bracket, wheels, caster and imported CAD part inertials to total mass and a planar inertia about the drive axle. It rotates each CAD inertia and shifts it from the part's center of mass to the axle. The pinned values give 0.96765631 kg and 0.00801187 kg m² about the axle. The caster and tyres share the static normal load. The URDF gives tyre friction of 1 and caster friction of 0.
- `+rosamr/rollingStep.m` and `+rosamr/Plant.m` integrate body speed and yaw at the original 1 ms step. A bounded wheel-ground impulse limits acceleration, deceleration and yaw when the ideal joint velocities demand more traction than available. The shaft rates still follow the pinned Gazebo velocity-mode joint commands. Wheel spin inertia contributes to the calculated shaft torque. That torque is diagnostic and never limits the motor or alters a sensor packet.
- `validation/exportReference.py` and `assets/referenceConfig.json` add SDF corridor collision boxes. `Plant.m` uses those solids and the existing robot collision footprint to stop at contact within a step. The optional kinematic model retains the prior pose integration and contact behavior.
- `+rosamr/run.m` adds opt-in diagnostics for perception, transport ages, controller and mission state, range and plant pose. It does not deliver these diagnostics to autonomy. `+rosamr/score.m` records speed and yaw-rate maxima and RMS from the true trajectory. `runRos2Task.m`, `runRos2Matrix.m` and `collectRos2Results.m` expose the plant selection and support independent matrix output folders.
- `validation/testRollingPlant.m`, `validation/corridorDiagnosis.m` and `validation/summarizeImprovement.py` cover the physical constraints, trace the corridor failure, and compare the before and after results.

The reference's `JointController` plugins command wheel velocity. The URDF supplies inertia and friction but no motor torque curve, torque cap, or response time. The reduced plant uses static support loads and constrained planar rolling. Gazebo's articulated contact solver, lateral skid or load transfer, rebound, vertical settling, motor transients, and full impact behavior remain outside the model. The same Harsh command FIFO applies the motor scale and time-dependent slip proxy before the plant. The encoder adapter independently converts shaft angle to the reference's slip-adjusted indicated angle. The plant does not apply either Harsh factor again. See [Gazebo JointController modes](https://gazebosim.org/api/sim/8/jointcontrollers.html).

## Numerical port equivalence

`verifyRos2Ports` was executed before any change and repeated after the plant edits in MATLAB 24.1.0.2537033 (R2024a), Windows x64. The Python fixture inputs and archived source were preserved. Algorithms, noise seeds, perception parameters, controller gains and timing were unchanged.

| Component | Executed comparison |
|---|---|
| Five-state EKF and wheel-only localization | 100 publications and checks each against the pinned Python version. Maximum state delta 6.11e-16 and covariance delta 6.94e-18. |
| Clean, Normal, New noise and Harsh sensor adapters | 245 ordered inputs per mode. Maximum finite encoder/IMU delta 5.55e-17. Reduced ToF agreed exactly. |
| Camera noise | Three 640 × 480 RGB inputs replayed in OpenCV and MATLAB. Maximum grayscale channel delta 2 levels and mean absolute delta below 0.014. |
| Lane detector and avoidance trajectory | Four RGB fixtures and 100 path samples against Python. |
| RoadFrame, TurnTrim, mission and control | 280 Python comparison ticks. Maximum numerical delta 8.47e-16. |
| Harsh transport and drive | 160 comparison ticks. FIFO, camera slots, inverse kinematics and watchdog agreed exactly. |
| Plant and synthetic sensors | 1 ms rate, source dimensions, RGB frames on both floors and 11 ToF rays. Targeted tests cover inertia, contact impulses, acceleration, deceleration, turning and stopping at box and corridor-wall contact. |

MATLAB dependency analysis of the launch, viewer, matrix and verification entry points listed MATLAB alone. The default traction launch and the optional kinematic launch were both exercised. For full-resolution New noise, seeds 21–25 use matching generated NumPy PCG64 noise sheets. Other seeds draw the additive sheet from a seeded MATLAB generator. Scalar draws use a CPython-compatible implementation. A bundled MATLAB JVM pixel kernel and the MATLAB-only pixel path gave identical outputs on the validation frames. The existing deterministic event order reproduces configured rates, timestamps, the reorder window and modeled delays. Live Gazebo and DDS startup phases, timing jitter and coincident callback ordering can differ.

## Corridor failure diagnosis

The baseline Task 2 Normal EKF run, seed 21, stopped moving at 36.30 s at axle pose (8.501, −0.727) m, yaw −0.175 rad. Both active maneuvers had ended. The equivalent plain run finished and stopped at x = 10.575 m with two maneuvers. Trajectory and ranges were reconstructed offline from logged poses and source geometry.

- At 26.00 s the corridor camera reported offset −0.059 m, heading +0.154 rad and confidence 1.00 on a nearly centered robot. Rendering the same sensor pose with a uniform floor returned +0.006 m, +0.008 rad with confidence 0.98. Removing corridor wall visuals alone reproduced the bad estimate. At 27.50 s, the textured frame lost the current lane and the uniform-floor frame recovered it. These interventions were confined to offline frames.
- The false detections updated RoadFrame. Its angle and center jumped to −0.170 rad and +0.740 m at 27.40 s, then froze. It was nearly 9 s old at the end of the turn. TurnTrim was finite, briefly at −0.129 rad/m at the jump and +0.126 rad/m at 30.50 s, and did not cause the stop. The controller continued issuing body commands during the maneuver, following the erroneous road frame.
- After the second maneuver, the current and adjacent lane estimates were unavailable or below confidence. The lane controller commanded zero. The ToF rays at the stopped pose hit `door_right_1` at 1.155 m, within the pinned 1.2 m threshold. The mission entered its waiting-for-adjacent state at 40.50 s, broadcast a stop at 40.60 s and subsequently timed out at 120 s. Lane, range, odometry and stop-message ages were within their watchdog limits, and the controller's failure latch stayed false.
- The CPU corridor renderer samples the pinned floor texture and uses simplified material colors. It does not reproduce Ogre2 lighting, shadows, reflections or texture filtering. No fresh Gazebo RGB frames were available to establish rendering parity or justify a renderer adjustment. The floor texture, lane threshold, controller, ToF geometry and mission safety rules were preserved.


The traction run took a different approach into the second maneuver. It began at 27.00 s and ended at 36.20 s, with a fresh RoadFrame and the axle back at y = −0.206 m at 36.30 s. It crossed the finish with the rear footprint at 41.56 s and stopped at x = 10.562 m. The minimum footprint-to-box gap was 10.11 cm and the minimum outer-tape gap was 5.55 cm. The repeated targeted run agreed with the matrix case. The floor texture still distorted some scanlines, so this result does not validate the renderer against Gazebo.

| Task 2 Normal EKF seed 21 | Floor | Before | After |
|---|---|---:|---:|
| Peak actual speed (m/s) | Plain | 0.30000 | 0.30000 |
| Peak actual yaw rate (rad/s) | Plain | 0.57616 | 0.57650 |
| Speed RMS (m/s) | Plain | 0.24435 | 0.24424 |
| Yaw rate RMS (rad/s) | Plain | 0.18074 | 0.18074 |
| Peak actual speed (m/s) | Corridor | 0.30000 | 0.30000 |
| Peak actual yaw rate (rad/s) | Corridor | 0.58485 | 0.57651 |
| Speed RMS (m/s) | Corridor | 0.13376 | 0.24252 |
| Yaw rate RMS (rad/s) | Corridor | 0.12307 | 0.18895 |

The corridor RMS values cover the full run, so the baseline includes the extended standstill before timing out.
[Diagnostic frame comparisons and traces](validation/improvement/corridor_diagnosis.log) · [Baseline plain control trace](validation/improvement/before_plain_diagnostics.csv) · [Baseline corridor control trace](validation/improvement/before_corridor_diagnostics.csv) · [Repeated numerical checks and traction diagnostics](validation/improvement/final_checks.log)

## Harsh wheel-only diagnosis

The pinned Harsh implementation scales delayed wheel commands and exaggerates encoder-indicated rotation separately. Wheel-only localization integrates those biased encoder rates and gets no gyro correction. Task 1 failed seeds 22, 23 and 25 by timing out beyond the physical finish. Task 2 seed 21 also timed out beyond the physical finish. In these cases the estimated along-track position never reached the mission criterion of 10.55 m. Task 2 seed 24 failed the outer-tape clearance check. Seeds 22, 23 and 25 made box contact, with meter-scale XY estimation error and approximately 1.60–1.71 rad yaw RMSE in the baseline. The targeted Task 2 seed 21 replay confirmed that estimated x peaked at 9.765 m in the baseline and 9.973 m in the traction model even though actual x exceeded 11.50 m in both. Each contact was scored independently from the autonomy inputs. The contact, encoder, timing and FIFO checks found no corresponding implementation error. The pinned published benchmarks have no Harsh wheel-only runs, so these failures cannot be matched to observed ROS2 outcomes.

## End-to-end validation

[Before-and-after matrix and published comparison](validation/improvement/REGRESSION.md) · [Per-run metrics and transitions](validation/improvement/matlab_runs.csv) · [Published ROS2 pairs](validation/improvement/ros2_comparison.csv) · [Preserved kinematic matrix](validation/MATRIX_SUMMARY.md)

In the executed regression, plain-floor EKF held at 40/40, plain-floor wheel-only held at 32/40 and the corridor improved from 3/4 to 4/4. The same three Harsh wheel-only runs encountered contact. Task 2 seed 22 ended its active change at 23.40 s in the traction run and still failed at the first box. All 50 published ROS2 pairs retained their pass/fail agreement. The median absolute difference in position RMSE fell from 0.514 cm to 0.149 cm. It rose from 1.690 cm to 2.031 cm for rear stopping margin, and rose by less than 0.04 cm for either clearance measure. The regression table records simulation and wall times separately.

The 84-case regression covers 80 plain-floor runs (both tasks, all noise modes, seeds 21–25, both localization modes) and four Normal corridor checks (seed 21). The published comparison joins 50 ROS2 rows on task, mode, seed and localization. The archived ROS2 benchmarks omit Clean and Harsh wheel-only and do not include per-run heading or timing. WSL has ROS 2 Humble but lacks the required `ros_gz_sim` and Gazebo executable. No fresh trace was collected, so numerical port agreement and benchmark agreement do not establish exact simulation equivalence.
