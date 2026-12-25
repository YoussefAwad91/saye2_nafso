# MATLAB ROS 2 lane robot

This standalone demo follows the simulation named in the supplied TA guide and `reference/commit.txt`. The reference is [YoussefAwad91/saye2_nafso, branch ahmed, commit 45129818e6532128f070200d9ea9789b6f00ed6e](https://github.com/YoussefAwad91/saye2_nafso/tree/45129818e6532128f070200d9ea9789b6f00ed6e).

## Start the demo

Extract the whole ZIP. Set MATLAB's **Current Folder** to **MATLAB_ROS2_Final**, the directory containing this README. Keep the subdirectories together. Start a fresh MATLAB session if you previously loaded a different version of this project.

```matlab
addpath(pwd)
[f1,r1] = animateTask1();
disp(r1.metrics)
[f2,r2] = animateTask2();
disp(r2.metrics)
```

Each animation computes a complete autonomous drive before opening its viewer. Click **Play** or drag the slider. Inspect the course, robot, estimated path, RGB camera, front range sensor, gyro and left/right encoders. You can close the first viewer and clear its recorded frames with `clear r1` before starting the second.

- **Task 1** follows the single lane and stops past the 10 m finish without changing lanes.
- **Task 2** starts in the right lane, passes the first box on the left, returns right to pass the second box and stops beyond the finish.

## Run without opening a figure

```matlab
r1 = runTask1();
disp(r1.metrics)
r2 = runTask2();
disp(r2.metrics)
```

Check `passed`, `reason`, `laneChanges`, `collisionEvents`, `positionRMSE_m`, `outerTapeGap_m`, `benchmarkBoxGap_m` (Task 2), `rearPastFinish_m` and `stopTime_s` under `metrics`. For a figure from the same run, retain camera and range frames using the fifth optional argument.

```matlab
r = runTask2('Normal',21,'filter','plain',true);
f = showRos2Run(r);
disp(r.metrics)
```

## Supported settings

The four task commands accept noise, seed, localization and floor in that order. No arguments selects the pinned ROS launch defaults and the traction plant.

| Option | Default | Other choices |
| --- | --- | --- |
| Noise | `'Normal'` | `'Clean'`, `'New noise'`, `'Harsh'` |
| Seed | 21 | Nonnegative integers |
| Localization | `'filter'` | `'wheels'` |
| Floor | `'plain'` | `'corridor'` |

```matlab
w = runTask2('Normal',21,'wheels','plain');
disp(w.metrics)
[f,r] = animateTask1('Clean',21,'filter','plain');
r = runTask2('New noise',24,'filter','corridor');
r = runTask2('Harsh',21,'filter','plain');
```

The equivalent explicit launchers are `runRos2Task(2,'Normal',21,'filter','plain')` and `animateRos2Task(2,'Normal',21,'filter','plain')`. Change the leading task number to 1 for Task 1.

## Requirements and robot model

Use base MATLAB with desktop graphics for the viewer. The project includes all maps, meshes, parameters, textures and noise data. The optional image kernel uses MATLAB's JVM and has a MATLAB fallback. The demo runs offline without a ROS toolbox, ROS nodes, Gazebo, Python or other add-on toolboxes.

The five-state EKF estimates x, y, heading, yaw rate and forward speed. Encoders supply speed and turn information. The gyro supplies yaw rate after stationary calibration. Camera observations and front range inform lane control and obstacle decisions. In wheels mode the wheels determine motion, and this pinned branch still requires a calibrated and fresh gyro stream for odometry publication. Ground truth belongs to the plant and the evaluator.

The robot, masses, inertias, sensor transforms, world geometry and gains are in `assets/referenceConfig.json`. The physical envelope is 262.6 × 213.1 × 111.8 mm. Total modeled mass is about 0.968 kg. Wheel radius is 42.5 mm, wheel track 183 mm and wheel friction coefficient 1. The front caster is frictionless. The 640 × 480 camera runs at 30 Hz, IMU at 100 Hz, front range sensor at 20 Hz with 11 rays and encoders at 50 Hz. Localization runs at 50 Hz, lane control at 20 Hz and mission publication at 5 Hz. Physics advances in 1 ms steps.

## Changes to the incoming MATLAB project

| Files | Change |
| --- | --- |
| `+rosamr/Mission.m` | Require adjacent confidence to meet the ROS threshold. When an obstacle requires a switch and confidence is NaN, hold the lane and request a stop. |
| `+rosamr/trajectory.m` | Reject nonfinite inputs, nonpositive or excessive clearance and invalid ordering of approach, passing and total distances. Valid trajectory equations are preserved. |
| `runTask1.m`, `runTask2.m`, `animateTask1.m`, `animateTask2.m` | Route the four normal commands to the pinned simulator and viewer. |
| `runRos2Task.m` | Default to Normal noise, consistent with the ROS launch and animation. Clean remains selectable. |
| `+legacy/runTask1.m`, `+legacy/runTask2.m`, `+legacy/animateTask1.m`, `+legacy/animateTask2.m` | Preserve the previous commands under the explicit `legacy.` prefix with their original signatures. |
| `runPhase3Tests.m`, `runPhase4Tests.m`, `runVisualizationTests.m` | Keep old checks connected to the historical data structures. |
| `README.md`, `TA_DEMO_GUIDE.txt`, `ROS2_VERIFICATION.md`, `MATLAB_CHANGES_FROM_NADA.md` | Update the demo instructions and label the two incoming verification documents as historical. |

Nada's `robotGeometry.m` and the other original supporting files are included. The earlier phase reports, screenshots, test fixtures and validation tables describe the supplied revisions. Use the commands above for this release.

## Scope and known differences

- MATLAB uses a reduced planar traction and contact model, a software camera and ray-box geometry. Gazebo's articulated contacts, rendering, scan generation and event timing can yield different trajectories and clearances. The original controller gains, robot parameters, obstacle locations and noise levels are retained.
- In the earlier local Task 2 rerun with wheel-only localization, New noise and seed 24, the benchmark box gap was **8.17 cm**. The [ROS driving record](https://github.com/YoussefAwad91/saye2_nafso/blob/45129818e6532128f070200d9ea9789b6f00ed6e/docs/benchmark/driving.csv) reports **0.61 cm**. Both passed. The earlier MATLAB Harsh wheel-only rerun at seed 22 had one contact and failed to finish. The published ROS table has no corresponding Harsh wheel-only record.
- All 50 paired published pass outcomes agreed with the supplied MATLAB records before these edits. The release check covers the normal demo and the corrected decisions. It uses the published ROS reference and does not establish live Gazebo or physical hardware parity.
- Full-resolution camera noise grids are bundled for seeds 21 through 25. Other seeds or sizes use a MATLAB noise generator. Pixel values can differ. Wheel channels use a fixed left/right order. MATLAB's deterministic event delivery approximates asynchronous ROS messages, and stop checks are simulated software decisions.

[ROS launch and task definitions](https://github.com/YoussefAwad91/saye2_nafso/blob/45129818e6532128f070200d9ea9789b6f00ed6e/src/gazebo/launch/sim.launch.py) · [Node settings](https://github.com/YoussefAwad91/saye2_nafso/blob/45129818e6532128f070200d9ea9789b6f00ed6e/src/gazebo/config/sim_params.yaml) · [Robot parameters](https://github.com/YoussefAwad91/saye2_nafso/blob/45129818e6532128f070200d9ea9789b6f00ed6e/src/description/config/robot_params.yaml)

