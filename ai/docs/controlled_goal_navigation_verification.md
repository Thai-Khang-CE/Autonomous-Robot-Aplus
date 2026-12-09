# Functional PPO/SAC goal pilots — 2026-12-08

**PASS within the separate functional-pilot scope.** PPO and SAC use hash-pinned seed 0 checkpoints, the current 11D adapter, wheel odometry, and the same candidate → supervisor → bridge → watchdog → DiffDrive path. No retraining and no ground truth fed to policy.

The goal is 0,60 m straight ahead of the robot, outside the 0,25 m success radius. Route clearance was checked using radius 0,209 m + margin 0,05 m at 61 points. This is a pilot outside the benchmark; IDs/starts/goals of the 390 frozen scenarios are unchanged.

| Policy | Outcome | Simulation time to goal (s) | Ground-truth distance (m) | Observed hold sim (s) |
|---|---|---:|---:|---:|
| SAC | success | 6.592 | 0.248391 | 1.012 |
| PPO | success | 6.684 | 0.247908 | 1.020 |

Success is calculated from Gazebo pose, rather than the worker's goal_reached state alone. An independent success CSV row confirms distance ≤0,25 m, |v|≤0,003 m/s, |ω|≤0,005 rad/s, dwell ≥1 simulation second. No contact events were recorded; contact endpoints were checked.

The robot was already stationary during goal hold before the terminal stop request, so terminal goal-stop metrics only verify continued stopping, not a moving-stop measurement. Evidence of stopping from nonzero is in six separate pulse qualifications on the same profile: `ai/evidence/candidate_physics_motion_20261208/qualification_summary.json`.

## Required limitations

The original validation scenario with substantial turning still TIMEOUTs after 120 simulation seconds: SAC GT 0,56980 m, PPO GT 0,51567 m. Odometry reported goal at about 0,248 m while estimated and actual positions differed by about 0,42–0,43 m. Successful straight-line pilots do not exclude turning errors, constitute benchmark success or replace negative runs.

The B1b pipeline demonstrated policy control, motion, simple goal arrival and stopping within measured profiles. Stage C accuracy/held-out comparison is incomplete. Frame/odometry and localization need auditing before batches; do not automatically change goals or success radius to fit odometry.

Evidence: `ai/evidence/controlled_goal_navigation_20261208/`, especially `functional_goal_acceptance.json`, `controlled_goal_pilot_manifest.yaml` in policy physics2ms evidence; each run has `result.json`, raw CSV/JSONL, independent_full_episode_audit and continuous clock guard logs. No commit/push/merge.
