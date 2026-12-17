# Controller benchmark (840 trials) | A* and FollowPath

**836/840 recorded trials passed.** The campaign has recorded 840 of 840 scheduled trials across 28 worlds.

A pass requires FollowPath to succeed within the deadline, a stable stop, no collisions and final Gazebo errors within 15 cm and 0.15 rad. Strict passes also meet both limits of 5 cm and 0.08 rad.

## Outcomes by controller

| Controller | Passed | Success rate | Strict passes | Stuck | Timed out | Collisions |
|---|---:|---:|---:|---:|---:|---:|
| DWB | 278/280 | 99.3% | 121/280 | 1 | 1 | 0 |
| MPPI | 278/280 | 99.3% | 264/280 | 2 | 0 | 0 |
| RPP | 280/280 | 100.0% | 117/280 | 0 | 0 | 0 |

## Matched performance

All three controllers succeeded on 276 matched route and repeat combinations. Means below use only those trials. Time follows the simulation clock. CPU usage covers the controller server as a percentage of one core.

| Controller | Time (s) | XY error (cm) | Yaw error (°) | Path RMSE (cm) | RMS jerk (m/s³) | CPU (%) |
|---|---:|---:|---:|---:|---:|---:|
| DWB | 42.11 | 5.23 | 1.19 | 3.40 | 3.36 | 55.99 |
| MPPI | 35.33 | 2.60 | 1.22 | 2.63 | 0.71 | 67.35 |
| RPP | 38.96 | 5.27 | 2.68 | 3.72 | 0.66 | 43.24 |

## Paired differences in success rates

Differences are in percentage points. The 95% confidence intervals use 5,000 bootstrap samples clustered by world.

- DWB minus MPPI +0.00 (95% CI -1.43 to +1.43).
- DWB minus RPP -0.71 (95% CI -1.79 to +0.00).
- MPPI minus RPP -0.71 (95% CI -1.79 to +0.00).

[Paired comparisons](paired.csv)

## Diagnostics

Other attempts recorded: 25. Shutdown warnings: 22. Missed control cycles: 1290.

[Trial data](trials.csv) · [Summary](summary.csv) · [Infrastructure log](infrastructure.csv)
