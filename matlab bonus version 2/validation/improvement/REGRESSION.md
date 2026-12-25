# Dynamics regression

The arrows show the preserved kinematic result followed by the result of the traction plant.
Clearances are minima, errors, pose and times are medians, and collisions count runs with any physical contact.
Wall time includes rendering and scoring and varies with concurrent MATLAB jobs. An em dash denotes an inapplicable metric.

| Group | Passes | XY RMSE (cm) | Yaw RMSE (deg) | Footprint clearance (cm) | Outer tape gap (cm) | Collision runs | Stop x (m) | Simulated stop (s) | Wall time (s) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Plain EKF | 40/40 → 40/40 | 3.394 → 3.081 | 0.190 → 0.192 | 4.649 → 4.630 | 1.740 → 2.466 | 0 → 0 | 10.573 → 10.571 | 44.200 → 44.200 | 44.999 → 50.774 |
| Plain wheel-only | 32/40 → 32/40 | 93.913 → 92.444 | 15.304 → 15.460 | 0.000 → 0.000 | -6.581 → -6.758 | 3 → 3 | 10.826 → 10.809 | 46.000 → 46.000 | 42.980 → 47.575 |
| Corridor | 3/4 → 4/4 | 78.498 → 78.518 | 10.463 → 10.330 | 10.245 → 10.114 | -48.003 → 5.433 | 0 → 0 | 10.928 → 10.928 | 46.900 → 45.300 | 112.718 → 125.679 |
| Harsh wheel-only | 2/10 → 2/10 | 315.121 → 222.607 | 66.283 → 66.435 | 0.000 → 0.000 | -6.581 → -6.758 | 3 → 3 | 11.238 → 11.248 | 120.000 → 120.000 | 21.498 → 28.328 |

## Recorded body velocities

Metrics are calculated from the 50 Hz true body trace. The original 84 matrix rows did not save speeds.
Detailed before-and-after speed comparisons for the two targeted tests are in the verification report.

| Group | Median peak speed (m/s) | Median peak yaw rate (rad/s) | Median speed RMS (m/s) | Median yaw rate RMS (rad/s) |
| --- | ---: | ---: | ---: | ---: |
| Plain EKF | 0.300 | 0.480 | 0.244 | 0.127 |
| Plain wheel-only | 0.300 | 0.473 | 0.244 | 0.086 |
| Corridor | 0.300 | 0.297 | 0.244 | 0.093 |
| Harsh wheel-only | 0.286 | 0.476 | 0.150 | 0.086 |

## Published ROS2 comparison

| Metric | Paired rows | Median absolute difference before → after (cm) |
| --- | ---: | ---: |
| Position RMSE | 50 | 0.514 → 0.149 |
| Benchmark box gap | 25 | 0.252 → 0.290 |
| Outer tape gap | 50 | 0.218 → 0.232 |
| Rear stopping margin | 50 | 1.690 → 2.031 |

Disagreed on pass or fail in 0/50 before and 0/50 after.

## Mission transitions and status changes

- `targetTransitions`: the event sequence differs in 0/84 runs. Where sequences agree, the median event shift is 0.050 s and the largest is 0.350 s.
- `activeTransitions`: the event sequence differs in 1/84 runs. Where sequences agree, the median event shift is 0.000 s and the largest is 1.850 s.
- `missionTransitions`: the event sequence differs in 1/84 runs. Where sequences agree, the median event shift is 0.000 s and the largest is 0.400 s.

| Floor | Task | Noise | Method | Seed | Status before → after | Stop x before → after (m) | Final result |
| --- | --- | --- | --- | --- | --- | --- | --- |
| corridor | 2 | Normal | filter | 21 | fail → pass | 8.501 → 10.562 | Passed |
| plain | 1 | Harsh | wheels | 22 | fail → fail | 11.517 → 11.526 | incomplete_run |
| plain | 1 | Harsh | wheels | 23 | fail → fail | 11.489 → 11.485 | incomplete_run |
| plain | 1 | Harsh | wheels | 25 | fail → fail | 11.517 → 11.518 | incomplete_run |
| plain | 2 | Harsh | wheels | 21 | fail → fail | 11.512 → 11.509 | incomplete_run |
| plain | 2 | Harsh | wheels | 22 | fail → fail | 4.048 → 3.741 | incomplete_run;rear_not_finished;box_overlap_or_uncertain;physical_footprint_contact;wrong_maneuver_count;stop_not_settled |
| plain | 2 | Harsh | wheels | 23 | fail → fail | 7.735 → 7.736 | incomplete_run;rear_not_finished;outer_tape_overlap_or_uncertain;box_overlap_or_uncertain;physical_footprint_contact;stop_not_settled |
| plain | 2 | Harsh | wheels | 24 | fail → fail | 11.067 → 11.070 | outer_tape_overlap_or_uncertain |
| plain | 2 | Harsh | wheels | 25 | fail → fail | 3.757 → 3.752 | incomplete_run;rear_not_finished;box_overlap_or_uncertain;physical_footprint_contact;wrong_maneuver_count;stop_not_settled |
