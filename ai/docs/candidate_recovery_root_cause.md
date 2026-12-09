# Candidate recovery and worker shutdown

## Two verified failures

1. Supervisor _stop updates _requires_new_command_after on every MISSING_COMMAND/STALE_COMMAND tick. When inference/delivery finishes after a waiting tick, a command still within its 300 ms TTL and created after arm/fault is rejected because the boundary keeps moving ahead. Two offline tests reproduce FAIL before the fix, PASS after the fix. The fix holds the boundary at arm/fault; if motion output is active and command is lost, it still updates the boundary once. An additional test ensures that a pre-fault command cannot reactivate. This is a confirmed logic error, not yet causal proof for each candidate in the old raw SAC.

2. The worker did not handle harness SIGINT, leading to KeyboardInterrupt and returncode 1 during teardown. Run disarmed_sac_diagnostic_01 proves the error; after the fix disarmed_sac_final_01 worker returncode 0, process group empty. Only intentional KeyboardInterrupt is handled; RuntimeError still propagates, cleanup errors are still reported and node destruction still runs.

## Verification

- 188 pytest PASS (33.83 s); two ROS packages build completed (44.3 s).
- Separate ROS fixture: 50 messages of each type PoseStamped, LaserScan, Odometry, Clock, String, TFMessage; no take error.
- zero_final_01: preflight PASS on final source; see verification_summary.json for child cleanup and zero-command counts.
- disarmed_sac_final_01: eight zero candidates, no arm, worker cleanup exit 0; this is a readiness/shutdown check, not proof of policy movement.
- Diagnostic adapter only in the evidence fixture, no ROS installation changes. Fault injection proves the exception topic is recorded and re-raised. The first session zero_diagnostic_01 had a SyntaxError in the adapter; preflight exit 0 does not count as instrumentation PASS. Failed adapter and log retained.
- Initial regression lacked PYTHONPATH/gz and had a collection error; log retained, rerun with correct overlays achieved 188 PASS.

## Remaining blockers

The historical RuntimeError at rclpy._take_subscription was not reproduced in the new runs. It is not attributed to SIGINT, NumPy ABI or the boundary bug without evidence. NumPy/OpenCV warnings persist. Historical watchdog 304.510 ms and publish 318.592 ms remain UNRESOLVED. Policy motion gate has not opened; no moving SAC/PPO in this round. Stage C lacks official scope.

Evidence: ai/evidence/supervisor_candidate_recovery/ (before_fix, after_fix, recovery_boundary_review, regression_final, build, fixtures, diagnostic logs and raw isolated runs). No commit/push/merge/main/Overleaf/checkpoint edits.


## Review in a new ChatGPT session

Handoff and review completed in conversation 6b14d93e-ed90-83ec-9f12-88838ee6d790. Review recommended verifying repeated commands, out-of-order, TTL and disarmed before runtime. Two tests added: duplicates retained only within the original TTL, out-of-order rejected without pushing the boundary indefinitely, new commands after the boundary forwarded; disarmed always zero. New regression: 190 passed, 1 warning in 35.79s, exit 0 (
egression_review.log). Production source has not changed further after the two-package build.

The ROS fixture with LaserScan containing Inf/NaN received all 50 messages of each type, without reproducing the exception (subscription_nonfinite.log). This does not imply Inf/NaN is safe for observation; safety validators remain unchanged. The result only eliminates the unsupported assertion that every Inf/NaN message causes a take error in this environment.

The historical take error has not been reproduced; the topic cannot be identified retrospectively from the old raw traceback. These PASS results do not replace runtime error verification requirements or open the policy motion gate.


## Additional decision tracing and shutdown fixture

Three isolated ROS fixtures received 999/1000/1000 LaserScan messages then SIGINT, all exit 0 and clean cleanup. RuntimeError was not reproduced; this does not prove SIGINT is the root cause. Raw lifecycle has PID/TID, boot ID, monotonic timestamps in subscription_shutdown_01..03.log.

Added supervisor_decision trace from the feedback and decision actually used in the tick, without taking a second snapshot. New-source regression: 190 passed in 36.63s. zero_decision_trace_01 preflight exit 0, complete trace dropped=0 and final commands zero; detailed results in decision_trace_verification.json. This is instrumentation/runtime zero-only PASS, not PASS for resolving the historical subscription error.


## RuntimeError diagnosis when SIGINT arrives during TF reception

Raw take-22100.jsonl and the lifecycle of disarmed_trace_01 can be joined on the same PID/TID 22100, boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf, and CLOCK_MONOTONIC. The worker starts take_message on /tf (tf2_msgs/TFMessage) at 64584142668516 ns. The harness sends SIGINT to the process group at 64584142741462 ns, 72,946 microseconds after take starts. Native take throws RuntimeError: Unable to convert call argument '0' to Python object at 64584143354988 ns, 613,526 microseconds after SIGINT. The worker returns code 1 during cleanup.

This is strong evidence of a reproducible shutdown error: SIGINT arrives exactly while the rclpy executor is receiving TF, followed by an error in take_message. There is no kernel signal trace or native stack to prove that the signal directly corrupts pybind conversion; therefore the conclusion is limited to a race between signal/shutdown handling and subscription take. This evidence does not explain historical watchdog 304,510 ms or publish 318,592 ms.

## Cooperative shutdown and new verification

ros_shutdown.py uses SIGINT/SIGTERM handlers that only set an Event, calls rclpy.init(..., SignalHandlerOptions.NO), then lets spin_once finish the current operation before exiting the loop. Worker and supervisor both use this path. Unexpected RuntimeError still propagates. Three disarmed policy-readiness runs disarmed_cooperative_02/03/04 each received 8 zero candidates, no arm, worker cleanup exit 0 and no new exception trace.

zero_cooperative_01, zero_postfix_02 and zero_postfix_03 achieved strict zero-only preflight: explicit arm, zero observation for at least 1 s, final Twists all zero, correlated stop received, largest lease refresh gaps respectively 112,233 / 134,343 / 131,915 ms, no watchdog expiry, complete trace summary and clean Gazebo exit. zero_postfix_04 passed preflight assertions and maintained zero, but ros2 launch did not stop after SIGINT/SIGTERM; the wrapper forced SIGKILL after 7 s grace, launcher return -9 and missing watchdog.jsonl.summary.json. Run 4 does not count as qualification PASS; the remaining runs stopped due to incomplete lifecycle/evidence.

Current regression: 192 pytest PASS (exit 0; NumPy/OpenCV ABI and Matplotlib/Axes3D warnings), two ROS packages build PASS, py_compile and git diff --check PASS. New raw evidence in ai/evidence/supervisor_candidate_recovery/zero_cooperative_01/, disarmed_cooperative_02/ through 04/, and zero_postfix_02/ through 04/. Run 4 does not identify the cause of the Gazebo shutdown stall; the stalled subsystem has not been observed. Gate 1 for policy motion remains BLOCKED, no SAC/PPO execution.
