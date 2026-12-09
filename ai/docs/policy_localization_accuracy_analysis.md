# Localization error in policy navigation

Two validation episodes using the 2 ms physics / 20 Hz LiDAR profile completed the full 120 s of simulation, with safe stops and complete traces. **Runtime/safety PASS; navigation TIMEOUT** for both. No success was recorded from the internal goal flag.

| Policy | Odom distance at first goal_reached (m) | Simultaneous GT distance (m) | SE(2) position error (m) | Final GT distance (m) |
|---|---:|---:|---:|---:|
| SAC | 0,248449 | 0,569720 | 0,431228 | 0,569797 |
| PPO | 0,247731 | 0,515605 | 0,422344 | 0,515670 |

The odom → world transform uses the recorded actual starting pose; the goal is not offset. Goal/candidate/checkpoint remain unchanged. Numerical 2D assumes accurate pose, while the current adapter uses wheel odometry. The discrepancy is confirmed; joint/contact evidence is insufficient to attribute its mechanism specifically to slip, wheel geometry or frame calibration. The body, joint origins, reference point and differential-drive equations must be audited before changing physics/calibration.

## Next approach

Retain odometry-only as a negative baseline; consider a versioned localization-assisted adapter using the existing map_server+AMCL and the same fixed map goal. This changes the information contract: the policy does not use a global planner, but localization uses a map. If implemented, disclose that difference, use the same initialization/map/limits for Nav2 and DRL, and freeze before held-out evaluation. Do not change the network/checkpoint or feed GT into inference.

Fresh TF receipt does not prove fresh localization correction. Jazzy source `amcl_node.cpp` (tag 1.3.14 available in the local archive) sends transforms stamped scan + transform_tolerance and has a branch that republishes an old transform. Track source/process, measurement stamp, filter correction/pose/covariance and epoch; the supervisor must independently check the new dependency, as well as the worker. Reference source: [Jazzy AMCL](https://api.nav2.org/nav2-jazzy/html/amcl__node_8cpp_source.html).

External review was sent and read in the correct Chrome profile nvviet05@gmail.com and the user-specified conversation, using skill `orca-computer-use`. ChatGPT only reviewed the report, did not independently inspect the repository/raw traces, and has no approval authority. Request and response UI snapshots are stored in `ai/evidence/policy_navigation_physics2ms_20261208/advisory_review_*.txt`. Actual source/measurements are the basis for decisions.

AMCL-assisted implementation and fault qualification are currently **NOT RUN**; the proposal is not assigned PASS. Do not open held-out evaluation merely because TF appears valid.
