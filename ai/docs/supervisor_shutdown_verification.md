# Verification of supervisor cleanup after SIGINT

## Conclusion

A shutdown check-then-use defect was reproduced through a production trace. The small fix has **offline regression PASS**, but ROS/Gazebo has not been run after the fix. The qualification attempt containing the defect remains **FAIL**; no relabeling. Gate 1 and 10-run qualification remain **BLOCKED**.

## Evidence before the fix

Raw run: `ai/evidence/prearm_shutdown_owner_qualification/run_01/`.

- `supervisor.log`: `KeyboardInterrupt` at `rclpy.spin` / executor waitset.
- In `finally`, `rclpy.ok()` takes the branch allowing final `_publish(Velocity())`; `_publish` calls `count_publishers`, then `RCLError: rcl node's context is invalid`.
- `supervisor.log.lifecycle.jsonl`: supervisor PID 680 receives SIGINT through the process group, exit 1, group empty.
- `validation_error.log`: missing `supervisor.jsonl.summary.json`, so Python trace tail completeness cannot be verified.
- `watchdog.jsonl.summary.json`: 230 events, dropped 0, writer joined. Watchdog max receive age 109.191 ms; no expiration event in the captured trace.
- `explicit_arm.json`, `preflight_stop_event.json`: arm accepted epoch 0; stop `preflight-459` received and acknowledged before teardown.
- `supervisor.jsonl`: 474 call/return pairs; all records zero. The missing summary prevents assurance of tail completeness.

This is a cleanup/evidence failure after stop ack. It must not be considered an in-arm watchdog expiry. It does not explain historical 304.510 ms / 318.592 ms.

## Code fix

In `ai/src/robot_aplus_rl/ros_command_supervisor.py::main`:

1. Catch `KeyboardInterrupt` from spin separately.
2. Clear the candidate and update emergency-stop state purely locally.
3. Do not publish/query the ROS graph after SIGINT, because the context can close asynchronously between check and use.
4. Use nested `finally` blocks to attempt input closure, node destruction, shutdown event recording, trace writer closure and `rclpy.try_shutdown` even if a cleanup step fails.
5. Do not swallow unexpected executor/ROS exceptions; the non-SIGINT branch only publishes zero best-effort while the context still reports valid.

Controlled stop still requires correlated downstream ack before teardown; process-loss fallback and watchdog 300 ms are unchanged. The fix does not prove physical stop.

## Tests after the fix

`ai/tests/test_supervisor_shutdown.py`: 7 offline fault-injection cases PASS (SIGINT does not publish after context race; unexpected executor error propagates; cleanup still runs on publish/input/trace close failure; constructor failure; context closed; writer close error propagates).

Current regression artifacts: `ai/evidence/prearm_shutdown_owner_qualification/run_01_review/current_regression/`.

- pytest: 175 PASS, 1 warning.
- `robot_aplus_description` + `robot_aplus_simulation` colcon build: PASS.
- py_compile: PASS.
- `git diff --check`: PASS.
- Exact command script: `current_regression/run.sh`.

These tests ran after the source fix but do not include ROS/Gazebo integration.

## Decision

- PASS: offline regression confirms teardown cleanup paths have been tested.
- FAIL: frozen qualification `run_01`, missing Python summary/supervisor exit 1.
- BLOCKED: Gate 1, because there is no ROS/Gazebo integration after the fix and no 10/10 zero-only qualification yet.
- NOT RUN: run_02–run_10, reset/re-arm on fixed code, moving-stop, PPO/SAC.

No commit created. All historical PASS/FAIL are preserved; watchdog 300 ms and emergency stop 0.85 s are unchanged.

## Integration verification after the fix: run FAIL due to Gazebo shutdown

After offline review, a new qualification attempt was created with manifest `8cd1c595220a646d93d438a1efbfdcf30e6a79f22a5b1fc9eb6726a406a84ae1`, without changing criteria or incorporating the attempt into historical runs. An initial configuration invocation used the wrong `GZ_PARTITION` prefix and was rejected by the guard before ROS/Gazebo (`ai/evidence/postfix_shutdown_qualification/run_01`); it is preserved unchanged. The separate corrected-prefix attempt is in `ai/evidence/postfix_shutdown_qualification_guarded`.

Corrected-prefix `run_01` actually armed zero-only and ended with correlated stop, but the validator **FAIL** because lifecycle evidence did not meet requirements. The fixed supervisor cleanup path was actually integrated in this run:

- Explicit arm accepted at epoch 0; current source status.
- 472 `cmd_vel_publish_call` and 472 `cmd_vel_publish_return`, all zero.
- Supervisor summary records 1937 records, `completed=true`, `dropped=0`, PID 863, matching boot ID.
- Supervisor receives SIGINT, exits 0; process group empty. Thus the supervisor cleanup path passes this integration.
- Watchdog records 114 receives and 114 lease refreshes; max command age 124.050 ms < 300 ms; no expiration observed in the trace. Stop `preflight-644` downstream received and acknowledged.
- **The whole run remains FAIL:** the strict validator requires the launch log to contain boot/drop completion, but the watchdog plugin summary was not written. The launch CLI received SIGINT at the correct owner, ROS children exited cleanly; the Gazebo server did not terminate within 5 s, launch escalated SIGTERM, then the harness timeout 7 s forced SIGKILL of the whole group. `launch.log.lifecycle.jsonl` ends `returncode=-9`; the criteria requiring no forced teardown and a clean Gazebo exit were violated.

The trace shows Gazebo shutdown stall as the direct cause of FAIL/missing lifecycle evidence: the plugin did not complete the Stop summary before the server was killed. Why the Gazebo server did not exit after SIGINT/SIGTERM remains **UNRESOLVED**. This is a separate blocker from the verified supervisor cleanup race; this launcher failure is not attributed to the supervisor fix.

The attempt stopped immediately: run_02–run_10 **NOT RUN**. No retry, no increased grace period, no watchdog or validator changes. No nonzero final command or motion. Historical watchdog 304.510 ms and publish 318.592 ms remain **UNRESOLVED**.

## Static Gazebo lifecycle analysis (no rerun)

Comparison of `command_watchdog.cpp` source with the run_01 journal:

- The plugin destructor calls `StopTrace()` first, then records `watchdog_lifecycle event=destroy`.
- `StopTrace()` sets `trace_stopping_`, notifies the worker, `join()`s the worker, writes `*.summary.json`, then writes `watchdog_trace_summary` to stderr.
- In the run, the launch journal shows Gazebo PID 718 and launch/timeout processes still present at stop; at wait timeout 7 s only PID 665, 666, 718 remain; PID 718 is in state `S`. SIGKILL is sent to the group and the launch wrapper ends `-9`.
- No `watchdog_lifecycle event=destroy`, `watchdog_trace_summary` or `watchdog.jsonl.summary.json` exists in the run. `watchdog.log.lifecycle.jsonl` is the `gz topic -e` process observing status (PID 668), not the plugin process.

This confirms that server/plugin finalization has not been observed to complete. This evidence alone cannot distinguish a plugin destructor not yet called from one already inside `StopTrace()` but waiting for worker `join()`/I/O. `wait_timeout` records process state `S` at one snapshot, not a kernel stack or confirmation of a blocking futex/lock. Therefore the Gazebo shutdown hang cause remains **UNRESOLVED**; deadlock or writer-thread hang are only source-supported hypotheses, not conclusions.

No production fix was applied to Gazebo/watchdog: evidence is insufficient to select a specific cause, and increasing grace or changing the plugin shutdown path could mask the defect instead of verifying it.
