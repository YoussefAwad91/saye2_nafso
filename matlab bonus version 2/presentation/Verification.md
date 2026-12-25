# Verification of the interactive MATLAB viewer

**Result**  |  Both default drives passed. All 16 comparisons matched the original standalone MATLAB results, including all 19,026 original camera frames. Fifteen drives succeeded. One drive was incomplete in both versions.

## Test setup

Windows, MATLAB R2024b Update 4, seed 21, plain sensor environment, original traction model, 120 s timeout. The reference is the validated standalone distribution tied to ROS 2 branch **ahmed** at **45129818e6532128f070200d9ea9789b6f00ed6e**. The source folder was an extracted ZIP outside a Git worktree. Its archive SHA-256 is `DF28C609D4327D7D9DA2EBA0411246FB3B68125B78ECC9F3A5109C1F598515CF`. OriginalSHA256.csv records the pre-development hashes. The package check verifies all 374 original files, including 93 MATLAB files, against those hashes and the original ZIP.

The original runTask1 and runTask2 commands were executed independently with capture enabled. The complete results were saved locally before the corresponding GUI comparisons. Each configuration was then computed afresh by the GUI. MATLAB isequaln checked every returned non-image field together, including beam geometry, and every RGB frame in consecutive blocks. No tolerance, smoothing or timestamp alignment was applied. This checks recorded truth, timestamps, estimated states, Pxx, Pxy and Pyy, wheel rates and angles, IMU, ToF, lane observations, control commands, maneuvers, mission requests and flags, terminal conditions and metrics. Full internal EKF covariance histories and unlogged controller internals are unavailable from the unchanged entry points.

## Results

| Task | Localization | Noise | Comparison | RGB frames | Drive | Time (s) | Lane changes | Contacts |
| --- | --- | --- | --- | ---: | --- | ---: | ---: | ---: |
| 1 | EKF | Clean | Exact | 1303 | Pass | 43.4 | 0 | 0 |
| 1 | EKF | Normal | Exact | 1303 | Pass | 43.4 | 0 | 0 |
| 1 | EKF | New noise | Exact | 1309 | Pass | 43.6 | 0 | 0 |
| 1 | EKF | Harsh | Exact | 508 | Pass | 44.4 | 0 | 0 |
| 1 | Wheel-only | Clean | Exact | 1303 | Pass | 43.4 | 0 | 0 |
| 1 | Wheel-only | Normal | Exact | 1381 | Pass | 46.0 | 0 | 0 |
| 1 | Wheel-only | New noise | Exact | 1333 | Pass | 44.4 | 0 | 0 |
| 1 | Wheel-only | Harsh | Exact | 567 | Pass | 49.6 | 0 | 0 |
| 2 | EKF | Clean | Exact | 1327 | Pass | 44.2 | 2 | 0 |
| 2 | EKF | Normal | Exact | 1327 | Pass | 44.2 | 2 | 0 |
| 2 | EKF | New noise | Exact | 1339 | Pass | 44.6 | 2 | 0 |
| 2 | EKF | Harsh | Exact | 530 | Pass | 46.4 | 2 | 0 |
| 2 | Wheel-only | Clean | Exact | 1333 | Pass | 44.4 | 2 | 0 |
| 2 | Wheel-only | Normal | Exact | 1423 | Pass | 47.4 | 2 | 0 |
| 2 | Wheel-only | New noise | Exact | 1369 | Pass | 45.6 | 2 | 0 |
| 2 | Wheel-only | Harsh | Exact | 1371 | Incomplete | 120.0 | 2 | 0 |

The Task 2 wheel-only Harsh run recorded two lane changes and zero contacts. The original score reported incomplete_run at the 120 s timeout. No motion, gains or safety decisions were changed to make that case pass. The comparison covers one seed and one sensor environment. It does not independently verify other seeds, Gazebo, live ROS, or hardware.

## Viewer checks

Each task was exercised through its controls, including playback, pause and resume, restart, seek, speed, camera switching, zoom, invalid seed rejection, pending changes, apply and run, and full screen. Changing one task left the other task's time and run count intact. Switching views or playback speed did not start a new drive or alter the stored result. GUI callbacks were invoked programmatically in the live MATLAB desktop.

Following adjustments to presentation geometry and labels, both final default runs were checked again including every RGB frame. The final presentation check also covers both launchers, the original viewer, task switching, windowed, maximized and full screen views, and a change to Clean, wheel-only, seed 22. The seed 22 check verifies reconfiguration only. The original camera and technical map remain separate from the cosmetic third lane marking for Task 1.

The videos show the full default drives at 2x, sampled at 15 video frames per second. VideoReader decoded both exports through their final frames. See RegressionLog.txt for counts and Regression.csv for numerical metrics. The screenshots are MATLAB figure captures. The added enclosure, ribbon, wiring, wall spacing, lighting and contact shadows approximate the photographs. They have no effect on measurements, collisions or estimation. Rapid changes in playback can skip displayed frames on slower machines. Both simulations compute synchronously, so the desktop can be busy while a configuration loads.
