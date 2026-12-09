# Runtime Isolation Recheck — 2026-12-07

## Purpose and limits

This recheck compares three no-motion profiles to isolate whether WSL rendering alone explains the previously observed scan/clock delays. It does not reproduce the historical 304.510 ms watchdog expiration or 318.592 ms supervisor publish interval, and it does not clear either historical finding. No policy worker, candidate command, arm request, nonzero final command, or navigation episode was run.

## Evidence

| Profile | Outcome | Measured evidence |
|---|---|---|
| Static GPU LiDAR only; no robot, command topic, bridge or watchdog | PASS for the sensor-only probe; not a safety qualification | 100 scans; wall scan gap median 50.060 ms, p90 53.378 ms, max 59.233 ms; simulated scan gap median 50 ms. Clock callback max gap was 554.703 ms and observed RTF was 0.878, so this profile does not establish the 300 ms simulator-health gate. |
| Robot plus ROS/Gazebo bridges; supervisor absent | PASS for bounded no-motion isolation | 116 ROS and 116 Gazebo scans; scan gap max 104.003 ms ROS / 104.150 ms Gazebo; clock gap max 224.205 ms ROS / 224.542 ms Gazebo. No /cmd_vel publisher was observed; odometry velocities stayed effectively zero. |
| Real supervisor process, intentionally disarmed; no worker/candidate and no arm request | INCOMPLETE as a gate run | 282 ROS and 287 Gazebo scans; scan gap max 120.367 ms ROS / 123.633 ms Gazebo. Clock max gap was 446.173 ms ROS / 446.269 ms Gazebo at startup between simulation timestamps 2 ms and 3 ms; later recorded intervals were at most about 131–133 ms. 239 observed final commands were all exactly zero; odometry remained effectively zero. |

The robot-plus-bridge profile used isolated ROS domain 223 and Gazebo partition `robot_aplus_robot_load_no_motion_20261207_02`. The supervisor profile used ROS domain 225 and Gazebo partition `robot_aplus_supervisor_no_motion_20261207_02`; both used `rmw_fastrtps_cpp` and the same WSL boot ID recorded in their summaries.

In the supervisor profile, ROS and Gazebo scan messages were matched by identical simulation timestamp (282 matched samples). The receipt-time difference median was 0.281 ms and maximum 15.294 ms. This is observer callback timing, not a direct one-way transport latency measurement.

## Gate-run limitation

The supervisor profile is preserved as INCOMPLETE. Its verification harness compared the observed `/cmd_vel` subscriber count with 1 even though the observer itself also subscribes to `/cmd_vel`; the captured maximum was 2. The endpoint snapshot showed one publisher GID. Its first discovery sample lacked node metadata, then the same GID had `command_safety_supervisor` metadata stable for 11.554 seconds. This probe did not bind that GID to a saved supervisor PID/start-time identity and did not invoke arm, so it is not an owner-prearm acceptance result.

The one-time 446 ms clock gap occurred before any arm request while the supervisor was disarmed. The offline alignment only establishes the observed wall interval and the 2-to-3 ms simulation timestamp change. It does not identify whether Gazebo update scheduling, clock publication, transport, or observer scheduling caused it. It is not evidence for the historical watchdog expiration cause.

## Environment interpretation

The WSL environment inspection reported Mesa llvmpipe (software rendering). However, the static sensor-only run had no explicit renderer override and still delivered scans near its 20 Hz schedule, while the robot-plus-bridge run remained below the 300 ms clock interval. These observations show that software rendering by itself is not sufficient to explain every earlier delayed scan. The heavier navigation configuration, plugin/resource contention, and startup scheduling remain possible but unproven causes. No renderer or physics setting was changed.

The current motion-safety fixture selects the qualification scan cadence in the launch source; this recheck used that fixture and preserved its existing 20 Hz qualification path. It did not alter the 300 ms sensor/watchdog freshness limit or the 0.85 s stop criterion.

## Regression

- Full pytest using the reused audit venv and ROS/Gazebo Python paths: **PASS**, exit 0, 344 passing progress markers. Exact log: [pytest_vendor_path_order_corrected.log](../evidence/focused_gate_recheck_20261207_02/pytest_vendor_path_order_corrected.log). The earlier environment-order collection failures are also preserved in that directory and are not counted as source regressions.
- ROS build in isolated temporary prefixes: **PASS**, both `robot_aplus_description` and `robot_aplus_simulation`; see [colcon_events.log](../evidence/focused_gate_recheck_20261207_02/colcon_events.log).
- Python compileall: **PASS**, `ai/src` and `ai/scripts`.
- `git diff --check`: **PASS**.
- Exact status snapshot and command summary: [git_status.txt](../evidence/focused_gate_recheck_20261207_02/git_status.txt), [session_verification.json](../evidence/focused_gate_recheck_20261207_02/session_verification.json).

## Decision

- No-motion sensor cadence and robot/bridge profiles: **PASS for the measured bounded probes only**.
- Supervisor owner/pre-arm gate: **INCOMPLETE**, not promoted to PASS.
- Historical B1b watchdog/publish latency root cause: **UNRESOLVED**.
- Stage C motion/benchmark gate: **BLOCKED**. Do not start PPO/SAC/Nav2 navigation from these no-motion results.
- Motion, training and benchmark: **NOT RUN** in this recheck.

Raw evidence is retained under [sensor-only probe](../evidence/stage_c_sensor_only_probe_20261207_01/), [robot/bridge no-motion probe](../evidence/stage_c_robot_load_no_motion_20261207_02/) and [disarmed supervisor no-motion probe](../evidence/stage_c_supervisor_no_motion_20261207_02/).
