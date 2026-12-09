# Stage C-SIM — Nav2 runtime stability

Date 2026-12-07. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

**Decision:** the pilot gate remains **BLOCKED**. Four isolated sessions used the near-goal pilot configuration, publishing only zero and requiring a 15 s observation window. All FAIL before granting a goal. The three scheduled stops from the previous round retain PASS within their measured scope.

| Run | Actual result |
|---|---|
| baseline_zero | FAIL before arm. The AMCL state-check CLI timed out repeatedly although the Nav2 log recorded AMCL activating. |
| native_lifecycle_zero | Direct GetState confirmed active state; FAIL before arm when the CLI query of the guarded command topic timed out at 3 s. |
| native_endpoints_zero | FAIL before arm. The Nav2 lifecycle manager reported async_send_request failed for behavior_server/get_state then canceled bringup. The observed GetState services showed three nodes not active yet. |
| llvmpipe_two_zero | GetState and endpoint ownership PASS. Both supervisor and watchdog armed with zero. FAIL at scan_stale, observation window not reached. |

Every session had 0 goals and 0 nonzero final commands. Raw results, resources, scan, clock and exit codes are in the [machine-readable summary](../evidence/stage_c_nav2_runtime_20261207_01/summary.json). Gate and wait timeout were unchanged after the experiments.

## Pre-arm check corrections

- Use a ROS GetState client on the existing observer/executor, querying each service through typed responses instead of a separate ros2 CLI process. Only accept PRIMARY_STATE_ACTIVE, retain the deadline and record service timing according to CLOCK_MONOTONIC. This change passed the AMCL CLI fault in the three subsequent sessions.
- Use the Gazebo Transport topic_info API to obtain publisher and subscriber counts and message types for both /model/robot_aplus/cmd_vel and /model/robot_aplus/guarded_cmd_vel. Still require exactly one Twist publisher per topic and check ROS/bridge ownership as before. The latest session recorded one publisher and one subscriber for both topics. The binding does not provide PID/GID through the fields used here. The snapshot does not replace evidence identifying the supervisor in ROS. [Actual endpoints](../evidence/stage_c_nav2_runtime_20261207_01/llvmpipe_two_zero/gazebo_command_endpoints.json).

## LiDAR under load

In the 2 thread run, the interval between the same two simulation samples at 7,05 and 7,10 s was **500,174 ms at Gazebo** and **475,167 ms at ROS**. When the runner FAIL, the ROS sample age was **344,570 ms**, exceeding 300 ms. There was a clock callback only 1,165 ms before the fault. This shows that the clock was still running around the fault and the scan gap already appeared on the native Gazebo observation path. Most of the gap is not attributed to the ROS bridge.

Setting LP_NUM_THREADS=2 reduced the observed Gazebo thread count from a maximum of 41 in the default-configuration run with a recorded PID to 21 in the test run. CPU PSI some avg10 near the fault in the 2 thread attempt was 33,19%. The default comparison attempt stopped early at lifecycle and had CPU PSI 15,38% near the fault, so the two loads are not equivalent. Renderer, WSL or CPU have not been proven to be the sole cause. The 2 thread experiment did not pass the gate and was not selected as the pilot configuration. [Mesa LLVMpipe](https://docs.mesa3d.org/envvars.html?highlight=variables), [resource measurements](../evidence/stage_c_nav2_runtime_20261207_01/llvmpipe_two_zero.resources.jsonl).

## Heartbeat and abort

The 2 thread run recorded invalid_heartbeat_clock_domain. Source inspection found that the monitor obtained monotonic time before reading the heartbeat. When the producer process atomically replaces the file between those operations, the calculated age can be negative. The order was changed to obtain time after reading, and a test was added to simulate a fresh heartbeat appearing during the read. The old log did not save the corresponding heartbeat value, so that reported fault cannot yet be attributed definitively to the discovered race. In the same run, the interval from the guard deciding to abort until the Gazebo CLI returned success was 1,675 s. The robot was stationary throughout the run, so there is no new mechanical stop latency measurement. [Abort trace](../evidence/stage_c_nav2_runtime_20261207_01/llvmpipe_two_zero/independent_abort_events.jsonl).

A Python Gazebo request through a thread is not used as a new arm path. The probe without a service showed a gap of approximately 706 ms between two executions of the monitoring thread while the request was waiting, exceeding the 250 ms lease. The probe is insufficient to determine the full duration of GIL retention, but the approach has not been shown to preserve heartbeat cadence.

The final heartbeat correction was tested offline. Gazebo after the final heartbeat correction, a goal-based pilot, PPO/SAC and the benchmark are **NOT RUN**. A runtime profile must maintain adequate synchronized scan/TF and abort within the current limits in a 15 s session before navigation. The watchdog threshold of 300 ms, E-stop of 0,85 s and heartbeat lease of 250 ms remain unchanged.

[Regression](../evidence/stage_c_nav2_runtime_20261207_01/pytest_final.log) · [Git status](../evidence/stage_c_nav2_runtime_20261207_01/git_status.txt).
