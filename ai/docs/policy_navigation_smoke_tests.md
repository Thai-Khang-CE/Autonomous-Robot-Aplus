# B33–B35: PPO/SAC policy smoke tests

**Scope:** Exploratory closed-loop motion in \`motion_safety_fixture\`, start \`(0,0,0)\`, goal \`(0.8,0)\` in odom. The world has finite 360-ray LiDAR returns. These are short interventions, not completed navigation or benchmark trials. The matching no-motion policy preflight and fingerprint are in [raw evidence](../evidence/controlled_navigation/policy_preflight_run2/). The ROS package build completed for both packages; the source tree's tests are recorded in \`regression_pytest.log\`.

The worker loads the original CPU Stable-Baselines3 archives with pinned SHA-256:
- PPO \`0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5\`.
- SAC \`9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54\`.

The source archives are read only and were not copied into Git. Policy candidates are \`TwistStamped\` on \`/cmd_vel_policy\`; the independent supervisor alone publishes ROS \`/cmd_vel\`, and the downstream Gazebo watchdog alone owns the DiffDrive command topic. A distinct scan bridge allows sensor-loss injection without removing the command path. Explicit worker qualification caps are 0.02 m/s and 0.04 rad/s. Fresh scan, odometry, TF and clock, ROS arm, Gazebo arm, watchdog lease and an external abort were required before movement. These caps are much lower than the trained 2D action limits (0.25 m/s and 0.7 rad/s); the policy action distribution and trajectory are therefore altered, with no evidence of trained-task success equivalence.

| Trial | Actual movement | Goal distance 0.8 m → final | Trigger | Result |
|---|---|---:|---|---|
| \`ppo_timeout_run5\` | PPO candidate, accepted command, odom and Gazebo pose | 0.797097 m | Paused worker / stale candidate | PASS short smoke; goal NOT reached |
| \`sac_timeout1\` | SAC candidate, accepted command, odom and Gazebo pose | 0.799693 m | Paused worker / stale candidate | PASS short smoke; goal NOT reached |
| \`ppo_sensor_loss3\` | PPO candidate, accepted command, odom and Gazebo pose | 0.797837 m | Isolated scan bridge killed | PASS short smoke; goal NOT reached |
| \`sac_estop2\` | SAC candidate, accepted command, odom and Gazebo pose | 0.799267 m | Gazebo emergency stop | PASS short smoke; goal NOT reached |
| \`ppo_nav1\` | PPO reached approximately x=0.015 m | Around 0.785 m from watchdog pose; no validated final result | 0.8 s navigation-window test | **FAIL safety acceptance**; details in [closed-loop safety](closed_loop_safety_results.md) |

For successful trials, \`run_config.json\`, \`candidates.csv\`, \`accepted_commands.csv\`, \`odometry.csv\`, \`gazebo_pose.csv\`, \`scan_health.csv\`, \`observations.csv\` (reconstructed 11D observation), \`watchdog.log\`, ROS and launch logs, and per-trial stdout are archived. Observation reconstruction uses nearest scan and odom timestamps; it is an independent trace, not an exact dump of the worker's internal inference input. Wall clearance is inferred from the known fixture boundaries, while an independent collision contact sensor was **NOT RUN**. Each successful trial reported more than 0.917 m nearest inferred wall clearance. No benchmark success rate is claimed.

Cold PyTorch startup and initial zero candidates caused earlier no-motion/measurement failures; their original logs remain preserved. The pre-arm scan check once mixed monotonic wall time with a ROS simulation timestamp. That harness defect was corrected to compare scan and odometry simulation stamps; failed attempts remain in the evidence directory. No failed attempt is relabeled PASS.
