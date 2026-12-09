<!-- English translation; original record unchanged. Source: ai/evidence/wsl_clock_rate_recovery_20261208/reports_before_gate_closure/policy_navigation_evaluation.md; SHA256: 6d2c7549b61fe18e54dd668bb69d5a44a95f47a23adca8805b81c71b7cebba0c -->

# B45–B47: policy evaluation in the Gazebo fixture

## Checks before the SAC run

At the start of this round, `feat/gazebo-policy-adapter` was at commit `e08c15715514c1af6f89e752ba25a7d78a96081a`, with a clean working tree. Source and [B38–B44 evidence](../evidence/stop_latency/) confirm event IDs across ROS/Gazebo and PPO 0.8 s stopping at 0.023823 s by pose and 0.050869 s by odometry. `STOP_TIME=0.85` in `qualify_gazebo_stop.py` is unchanged. Stopped-speed thresholds are 0.003 m/s and 0.005 rad/s over a 0.20 s simulation-time window. SAC checkpoint SHA-256 is `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`; the harness checks it before ROS/Gazebo creation.

## SAC 0.8 s result

**FAIL at the pre-arm gate; motion NOT RUN.** The valid-domain trial uses an isolated fixture, `/cmd_vel_policy`, a sole supervisor on `/cmd_vel`, a sole Gazebo watchdog on the DiffDrive command route and the approved preflight fingerprint. The harness checks 360 finite LaserScan rays, odometry and topic ownership before waiting for a policy candidate. No sufficiently fresh nonzero candidate arrives during the 8 s pre-arm window. Worker logs show `invalid_clock` then `clock_rewound`; `RosPolicyInputs` and the adapter latch fail-safe on rewind, so policy commands stay zero. No ROS/Gazebo motion arm occurs.

The [original watchdog log](../evidence/controlled_policy_navigation/sac_080/watchdog.log) and [pose CSV extracted from it](../evidence/controlled_policy_navigation/sac_080/gazebo_pose.csv) have 105 `awaiting_command`, 800 `zero_only`, 1071 `expired` samples; `max |x|=|y|=|yaw|=0`. Here `expired` means expiration of a zero command, not evidence of stopping from motion. There is no correlated stop event, progressing trajectory, stop latency or goal outcome to mark PASS. The [failure summary](../evidence/controlled_policy_navigation/sac_080/failure_summary.json) explicitly marks NOT RUN fields.

The first invocation used ROS domain 241, invalid under DDS port limits, and a nonexistent `tee` directory; the trial did not start. The [setup-failure record](../evidence/controlled_policy_navigation/setup_attempt.txt) is transcribed from the console, not a raw log. The next invocation with domain 180 is the SAC trial analyzed above. Without raw `/clock`, the rewind's cause is not established; starting the worker before Gazebo is a hypothesis to verify, not a conclusion.

Navigation success is defined in `ai/configs/environment.yaml`: robot-center distance to goal ≤0.25 m. This SAC trial did not move, so **there was no navigation success**. The preceding PPO 0.8 s trial only reduced distance from 0.8 m to about 0.795 m; it did not reach the goal either.
