# Stage C-SIM — scheduled-stop verification and Nav2 pilot gate

Date 2026-12-07. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

## Decision

The issue of commands being published past the deadline has been resolved and verified for scheduled Gazebo pulses. The near-goal Nav2 pilot remains **BLOCKED** by the sensor/TF gate and an unstable abort lease immediately after arm. The pilot configuration has not sent a goal. PPO, SAC and the held-out benchmark have not run in this round.

## Scheduled stop

- The runner confirms the same CLOCK_MONOTONIC deadline at the supervisor and watchdog before allowing a pulse. C++ only exposes the service when the watchdog runs in benchmark mode, requires the robot to be armed with a valid zero command and only accepts a deadline in the future. Python only enables the parameter in the selected test session and does not allow extension.
- The supervisor stops issuing further nonzero commands in the final 50 ms before the deadline to limit commands in transit. At the deadline it latches zero. The watchdog checks the deadline in the command receive path and in the Gazebo update step, latching and zeroing wheel targets as soon as a processing step occurs. After the deadline the runner still sends a stop with an event ID and requests an independent abort as before.
- The watchdog threshold of 300 ms, stop of 0,85 s, dwell of 0,20 s in simulation time and the check for no nonzero commands after the trigger still apply. This feature verifies a predetermined stop; it has not reverified reaction timing for random faults.
- The first zero-only attempt remains FAIL because it used the wrong ROS response field. After correction, both owners latch the deadline in the trace; zero-only PASS with zero displacement and rotation. [Zero-only result](../evidence/stage_c_scheduled_stop_20261207_01/zero_corrected/result.json).

| 0,5 s pulse | Status | Gazebo / odometry, from deadline | Maximum remaining displacement | Maximum remaining rotation |
|---|---|---|---|---|
| 0,02 m/s, straight | **PASS** | 12,385 / 50,828 ms | 0,340 mm | 0,000029 rad |
| 0,02 m/s, +0,04 rad/s | **PASS** | 4,913 / 30,420 ms | 0,380 mm | 0,000760 rad |
| 0,02 m/s, −0,04 rad/s | **PASS** | 12,519 / 61,326 ms | 0,360 mm | 0,000720 rad |

All three tests had motion before stop and met the measured-stop criteria and observation time. There were no nonzero final commands after the deadline in the trace or observer. [Summary of all runs and latch timestamps](../evidence/stage_c_scheduled_stop_20261207_01/measured_run_summary.json). The old FAIL caused by publishing after the trigger remains intact. [Old trace and callback order](navigation_stop_trigger_ordering.md).

## Nav2 preflight and result limitations

- Nav2 zero-only with the initial configuration PASS. The Gazebo endpoint representation was converted to a string when writing JSON, evidence export failure now invalidates the result, and nonzero Nav2 commands are blocked when a goal has not been sent. The check after these corrections saved the full CSV set. [Result](../evidence/stage_c_scheduled_stop_20261207_01/nav2_zero_evidence/result.json).
- The separate pilot uses a goal 0,60 m ahead in the existing validation world, checks a 0,258 m buffer on the occupancy map and limits commands to 0,02 m/s / ±0,04 rad/s. The pilot is outside the frozen evaluation set. [Plan and hash](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_plan.json).
- The first pilot zero-only gate FAIL before arm because the ready marker arrived 312,543 ms after the runner reported timeout. The correction increased the disarmed initialization time limit to 5 s and checks boot ID, PID, creation time and the 250 ms heartbeat lease. The next attempt passed this handshake. [FAIL before arm](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero/result.json).
- The next pilot zero-only gate FAIL in the post-arm window at scan_stale and map_odom_tf_invalid_or_unsynchronized. At FAIL, the ROS scan was 320,673 ms old and map → odom TF was 313,126 ms old. The interval between consecutive scans around the fault was 350,960 ms in Gazebo and 349,714 ms in ROS. Both changed from simulation timestamp 15,80 to 15,85 s. This confirms that the gap already appeared at the Gazebo observation source. The contribution of renderer load, CPU or scheduling to the gap has not been determined. [Failed run](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero_recovered/result.json), [zero snapshot](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero_recovered/exception_stop_observation.json).
- In the same run, independent abort recorded heartbeat_expired during the Gazebo arm call lasting 1,220 s. The abort process was still calling the service after deciding to stop. The watchdog latched approximately 1,084 s after the guard detected heartbeat expiry. All final commands were zero and there was no goal. There is no stop measurement from a moving state for this run. [Abort events](../evidence/stage_c_scheduled_stop_20261207_01/nav2_pilot_zero_recovered/independent_abort_events.jsonl).
- The runner now refuses renewal after detecting a lease gap in the main process, including after a slow heartbeat write, and rechecks immediately before granting permission to send a goal. The live heartbeat uses atomic rename and omits disk synchronization for the heartbeat alone. The stop trigger and logs are still durably written as before. A Gazebo session has not been tested after the final heartbeat changes. The performance fault in the recent run does not provide enough information to attribute it to fsync or a specific ROS/Gazebo stage.

The two historical faults of 304,510 ms and 318,592 ms remain UNRESOLVED. No official benchmark, training, hardware, commit, push or merge. The pilot gate requires adequate scan/TF, heartbeat and abort response in a configuration with Nav2 before allowing a goal.

## Checks and Git

Two independent ROS builds PASS. The build without the Windows PATH completed in 13,4 s; the one with the Windows PATH also completed but had waited at p9_client_rpc. This does not prove the cause of the sensor stall. [Build](../evidence/stage_c_scheduled_stop_20261207_01/build.log), [Linux PATH build](../evidence/stage_c_scheduled_stop_20261207_01/build_linux_path.log), [regression](../evidence/stage_c_scheduled_stop_20261207_01/pytest_final.log), [Git status](../evidence/stage_c_scheduled_stop_20261207_01/git_status.txt).
