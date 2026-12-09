# Bounded PPO/SAC pilots — 2026-12-08

The current configuration PASSed four separate pilots, 1,5 then 2,5 wall-clock seconds per PPO/SAC checkpoint. These verify movement and stopping; navigation is not completed and they do not count toward the benchmark.

| Run | Result | Maximum Gazebo displacement (m) | Gazebo / odom stop (s) | Goal reached |
|---|---|---:|---|---|
| sac15_01 | PASS | 0.010144 | 0.015434 / 0.040159 | No |
| ppo15_01 | PASS | 0.010424 | 0.027750 / 0.172107 | No |
| sac25_01 | PASS | 0.019803 | 0.004910 / 0.032298 | No |
| ppo25_01 | PASS | 0.017786 | 0.032084 / 0.162212 | No |

A preceding zero-only run on the same revision PASSed. Supervisor/watchdog traces lost no records; commands after the deadline were zero, publisher ownership was exclusive, arm explicit, and clock/epoch/sensor/TF and independent abort were audited. Each run has `result.json`, `independent_audit.json`, trajectory CSV, worker/supervisor/watchdog JSONL, checkpoint SHA-256 and cleanup log.

Pilot limits remained 0,02 m/s and ±0,04 rad/s. The maximum 2,5 s deadline was within the supervisor's existing 3 s bound; historical smoke windows remain 0,8 s policy / 0,5 s synthetic. The 300 ms watchdog, 0,85 s stop threshold and 0,20 simulation-second dwell are unchanged. Checkpoints, physics, acceleration, QoS and executor were unchanged.

The initial goal was about 95,8° left of the robot heading. Goal distance increased slightly during these short windows as the robot moved forward and rotated. This must not be recorded as goal progress or goal completion. At a 0,02 m/s cap, 120 simulation seconds permit at most 2,4 m, less than the required distance for this scenario; an appropriate speed needs qualification before benchmarking.

Pilot revision regression: **469 pytest PASS**, two ROS package builds PASS, py_compile and diff-check PASS. These results belong to the pilot revision before the subsequent envelope qualification change; do not substitute them for tests on the new revision.

Evidence: `ai/evidence/controlled_policy_pilot_20261208/`, including scripts, commands/exit codes, regression logs and source-before. Historical 304,510 ms / 318,592 ms failures remain UNRESOLVED; new PASSes do not relabel history.
