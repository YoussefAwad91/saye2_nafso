# Executed MATLAB matrix

Plain-floor matrix: 80 of 80 combinations recorded, 72 passes.
Corridor checks: 4 recorded, 3 passes.
Published driving rows matched by task, noise, localization and seed: 50.

| Floor | Task | Noise | Localization | Passes | Median XY RMSE (cm) | Median yaw RMSE (deg) | Minimum footprint clearance (cm) | Runs with collision | Median stop x (m) | Median rear finish (s) |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|
| corridor | 1 | Normal | filter | 1/1 | 1.249 | 0.160 | — | 0 | 10.604 | 40.160 |
| corridor | 1 | Normal | wheels | 1/1 | 155.521 | 20.459 | — | 0 | 11.251 | 40.180 |
| corridor | 2 | Normal | filter | 0/1 | 1.474 | 0.468 | 10.245 | 0 | 8.501 | — |
| corridor | 2 | Normal | wheels | 1/1 | 160.469 | 21.013 | 10.598 | 0 | 11.391 | 41.420 |
| plain | 1 | Clean | filter | 5/5 | 0.494 | 0.000 | — | 0 | 10.604 | 40.160 |
| plain | 1 | Clean | wheels | 5/5 | 0.494 | 0.000 | — | 0 | 10.604 | 40.160 |
| plain | 1 | Harsh | filter | 5/5 | 21.435 | 0.182 | — | 0 | 10.202 | 42.700 |
| plain | 1 | Harsh | wheels | 2/5 | 592.078 | 60.067 | — | 0 | 11.489 | 43.320 |
| plain | 1 | New noise | filter | 5/5 | 7.289 | 0.501 | — | 0 | 10.623 | 40.200 |
| plain | 1 | New noise | wheels | 5/5 | 74.432 | 10.047 | — | 0 | 10.812 | 40.280 |
| plain | 1 | Normal | filter | 5/5 | 1.456 | 0.182 | — | 0 | 10.606 | 40.160 |
| plain | 1 | Normal | wheels | 5/5 | 155.757 | 20.483 | — | 0 | 11.258 | 40.140 |
| plain | 2 | Clean | filter | 5/5 | 0.513 | 0.052 | 10.908 | 0 | 10.570 | 41.100 |
| plain | 2 | Clean | wheels | 5/5 | 0.532 | 0.166 | 10.871 | 0 | 10.576 | 41.080 |
| plain | 2 | Harsh | filter | 5/5 | 20.579 | 0.201 | 7.369 | 0 | 10.231 | 45.240 |
| plain | 2 | Harsh | wheels | 0/5 | 222.365 | 91.893 | 0.000 | 3 | 7.735 | 45.510 |
| plain | 2 | New noise | filter | 5/5 | 7.423 | 0.532 | 4.649 | 0 | 10.667 | 41.120 |
| plain | 2 | New noise | wheels | 5/5 | 75.384 | 10.301 | 3.887 | 0 | 10.772 | 41.160 |
| plain | 2 | Normal | filter | 5/5 | 1.468 | 0.192 | 10.901 | 0 | 10.573 | 41.100 |
| plain | 2 | Normal | wheels | 5/5 | 159.990 | 20.977 | 9.355 | 0 | 11.370 | 41.100 |

## Published driving comparisons

| Metric | Paired rows | Median absolute MATLAB–ROS2 difference |
|---|---:|---:|
| Position RMSE (cm) | 50 | 0.514 |
| Benchmark box gap (cm) | 25 | 0.252 |
| Outer tape gap (cm) | 50 | 0.218 |
| Rear stopping margin (cm) | 50 | 1.690 |

Pass/fail classification disagreed on 0 of 50 keyed pairs.
Per-seed deltas, mission transitions and timing are in the two CSV files.

## Failed MATLAB cases

| Floor | Task | Noise | Loc. | Seed | Stop x (m) | Reasons |
|---|---:|---|---|---:|---:|---|
| corridor | 2 | Normal | filter | 21 | 8.5010 | incomplete_run;rear_not_finished;outer_tape_overlap_or_uncertain |
| plain | 1 | Harsh | wheels | 22 | 11.5174 | incomplete_run |
| plain | 1 | Harsh | wheels | 23 | 11.4892 | incomplete_run |
| plain | 1 | Harsh | wheels | 25 | 11.5172 | incomplete_run |
| plain | 2 | Harsh | wheels | 21 | 11.5119 | incomplete_run |
| plain | 2 | Harsh | wheels | 22 | 4.0485 | incomplete_run;rear_not_finished;box_overlap_or_uncertain;physical_footprint_contact;wrong_maneuver_count;stop_not_settled |
| plain | 2 | Harsh | wheels | 23 | 7.7352 | incomplete_run;rear_not_finished;outer_tape_overlap_or_uncertain;box_overlap_or_uncertain;physical_footprint_contact;stop_not_settled |
| plain | 2 | Harsh | wheels | 24 | 11.0669 | outer_tape_overlap_or_uncertain |
| plain | 2 | Harsh | wheels | 25 | 3.7567 | incomplete_run;rear_not_finished;box_overlap_or_uncertain;physical_footprint_contact;wrong_maneuver_count;stop_not_settled |
