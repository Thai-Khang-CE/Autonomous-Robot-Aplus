# Controller benchmark (840 trials) | A* and FollowPath

**836/840 recorded trials passed.** The campaign has recorded 840 of 840 scheduled trials across 28 worlds.

A pass requires FollowPath to succeed within the deadline, a stable stop, no collisions and final Gazebo errors within 15 cm and 0.15 rad. Strict passes also meet both limits of 5 cm and 0.08 rad.

## Outcomes by controller

| Controller | Passed | Success rate | Strict passes | Stuck | Timed out | Collisions |
|---|---:|---:|---:|---:|---:|---:|
| DWB V3C-E | 278/280 | 99.3% | 121/280 | 1 | 1 | 0 |
| MPPI | 278/280 | 99.3% | 264/280 | 2 | 0 | 0 |
| RPP V2 | 280/280 | 100.0% | 117/280 | 0 | 0 | 0 |

## Matched performance

All three controllers succeeded on 276 matched route and repeat combinations. Means below use only those trials. Time follows the simulation clock. CPU usage covers the controller server as a percentage of one core.

| Controller | Time (s) | XY error (cm) | Yaw error (°) | Path RMSE (cm) | RMS jerk (m/s³) | CPU (%) |
|---|---:|---:|---:|---:|---:|---:|
| DWB V3C-E | 42.11 | 5.23 | 1.19 | 3.40 | 3.36 | 55.99 |
| MPPI | 35.33 | 2.60 | 1.22 | 2.63 | 0.71 | 67.35 |
| RPP V2 | 38.96 | 5.27 | 2.68 | 3.72 | 0.66 | 43.24 |

## Paired differences in success rates

Differences are in percentage points. The 95% confidence intervals use 5,000 bootstrap samples clustered by world.

- DWB minus MPPI +0.00 (95% CI -1.43 to +1.43).
- DWB minus RPP -0.71 (95% CI -1.79 to +0.00).
- MPPI minus RPP -0.71 (95% CI -1.79 to +0.00).

[Paired comparisons](metrics/combined840/paired.csv)

## Diagnostics

Other attempts recorded: 25. Shutdown warnings: 22. Missed control cycles: 1290.

[Trial data](metrics/combined840/trials.csv) · [Summary](metrics/combined840/summary.csv) · [Infrastructure log](metrics/combined840/infrastructure.csv) · [Breakdown by environment](analysis/REPORT_VI.md)

The trial and infrastructure CSVs retain the original run directory identifiers in the `folder` column. Raw telemetry and retry directories are kept in the local run archive.

## Test design

Each of the 28 worlds contributed 10 routes. Each controller ran once per route. All three controllers shared the same NavFn A* path, seed, endpoints and deadline for each route.

Motion metrics compare routes completed by all three controllers. Confidence intervals use 5,000 bootstrap samples clustered by world.

CPU usage, missed control cycles and real-time factor depend on host scheduling. The completion-time table uses the Gazebo simulation clock.

[Statistics](metrics/combined840/statistics.csv) · [Smoothness](metrics/combined840/smoothness.csv) · [Localization](metrics/combined840/localization.csv)

## Figures

![Overview](figures/combined840/overview.png)

![Outcomes](figures/combined840/outcomes.png)

![Success Rate](figures/combined840/success_rate.png)

![Navigation Time](figures/combined840/navigation_time.png)

![Path Tracking Rmse](figures/combined840/path_tracking_rmse.png)

![Goal Accuracy](figures/combined840/goal_accuracy.png)

![Obstacle Clearance](figures/combined840/obstacle_clearance.png)

![Motion Smoothness](figures/combined840/motion_smoothness.png)

![Oscillation](figures/combined840/oscillation.png)

![Computational Cost](figures/combined840/computational_cost.png)

![Localization](figures/combined840/localization.png)

![Paths](figures/combined840/paths.png)
