# B1b SAC timeout-fault verification

## Current update — abort and fault recovery reverified

**PASS for the bounded smoke/fault gate on the tested fixture**: 10/10 independent zero-only sessions on the same fingerprint; 1.149 final commands all zero; max lease age 165,674 ms < 300 ms; maximum deadline-abort-to-pose-E-stop time 33,636 ms. New moving-stop PASS 16,161/18,940 ms (Gazebo/odometry). SAC inference timeout stopped in 138,507/204,346 ms; PPO LiDAR loss stopped in 248,539/329,282 ms; both recovered input without automatically re-arming/resuming motion. Stop threshold 0,85 s and simulation dwell 0,20 s remain unchanged.

The late-starting abort client was replaced by an independent native client prepared before arm, recording actual request boundaries and waiting for sufficient data after latch. timeout_03 remains FAIL; faulty wrappers/validators and the domain 233 batch are all preserved and are not aggregated into PASS. Cause details, limitations and 412 PASS regression: [independent abort verification](independent_abort_timing_verification.md). Raw summary: [current_evidence_audit.json](../evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/current_evidence_audit.json).

Historical watchdog 304,510 ms, publish 318,592 ms and rclpy failures remain UNRESOLVED. The new results close the specific E-stop observation and fault-recovery blockers on the tested bounded configuration; they do not demonstrate completed goal navigation or the Stage C benchmark. A Stage C configuration with different Nav2/world load must be verified accordingly. The PASS/FAIL/BLOCKED decisions below are historical and must be read according to their run/fingerprint.

## Record preserved from previous passes


## Decision

**Gate B1b currently BLOCKED / NOT REVERIFIED.** Zero-only preflight on the current fingerprint PASS, but the following SAC timeout-fault run ended FAIL before saving complete results. Offline replay confirms that the main stop branch (supervisor publishes zero when the candidate is stale) met the original stop limit; the independent E-stop branch has not been fully measured using pose/odometry after latch. No further motion was run in this cycle.

Historical watchdog **304,510 ms**, publish **318,592 ms**, and rclpy subscription failures remain **UNRESOLVED**. No new result explains or removes those failures. Do not run Stage C navigation/benchmark.

## Configuration and source evidence

- Branch: feat/gazebo-policy-adapter; HEAD at the beginning of the pass: 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.
- Run SAC: ai/evidence/b1b_fault_closure_current_20261208/timeout_03/.
- Harness fingerprint in run_config.json: verify_policy_navigation.py SHA-256 731d2198094c177e7990d15372b9bed657e82691e5b5451272800b911a5a3968.
- Existing SAC checkpoint, not modified/trained: SHA-256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54.
- Supervisor/watchdog/Gazebo traces use CLOCK_MONOTONIC, boot ID 52dd9e54-ea03-480f-b64d-38c797ce6fe3; clock epoch 0. Do not pair Twist messages by zero payload.

## Timeline SAC timeout_03

| Event | Monotonic wall | Since fault |
|---|---:|---:|
| Policy fault SIGSTOP worker, epoch 0 | 21094.080059 s | 0 |
| Supervisor stale_command decision | 21094.372555 s | 292,5 ms |
| Supervisor zero publish completed | 21094.374575 s | 294,5 ms |
| ROS reader observed zero | 21094.374914 s | 294,9 ms |
| Gazebo confirmed zero wheel targets | 21094.389126 s | 309,1 ms |
| Odometry confirmed stationary for the required dwell | 21094.445989 s | 365,9 ms |
| Last ground-truth sample in harness snapshot | 21095.384361 s | 1,304 s |
| Watchdog/plugin recorded estop_request | 21095.488382 s | 1,408 s |

Offline reconstruction on the CSV uses the same criteria and constants as verify_stopping():

- Stop threshold: **0,85 s**; Gazebo **0,3091 s**, odometry **0,3659 s**.
- Maximum displacement after fault: **0,001659 m**, limit **0,04 m**.
- Maximum rotation: **0,005378 rad**, limit **0,03 rad**.
- Watchdog maximum command age after fault: **70,355 ms**, limit **300 ms**; watchdog expiration: **0**.
- Final nonzero command after the first zero: **0**.

This is a PASS for the supervisor-stop branch in offline replay, **not a PASS for the entire run**.

## Cause of the integrated run FAIL

The run ended with exit code **1**, at verify_policy_navigation.py:1085, when min(... emergency_stop ...) received an empty set. The harness waited a fixed wall interval, then froze the ground-truth list before the asynchronous abort service was recorded. The plugin recorded E-stop **104,0 ms after the final ground-truth sample**, so the assertion could not see that state.

The abort process started at 21093.669443 s, configured to sleep 0,90 s (expected time 21094.569443 s); the plugin recorded estop_request at 21095.488382 s, or **0,9189 s after the expected time**. The actual request-send time from the CLI client was not separately instrumented, so this difference cannot be attributed to shell scheduling, CLI startup, Gazebo Transport or the plugin callback. This is an observed gap, not a causal diagnosis.

During cleanup, the harness called the service again, wrote fault_release.json and resumed the worker after E-stop had latched. Cleanup operations do not replace pose/odometry evidence after E-stop. The run did not create fault_timeline.json, fault_recovery_start.json, fault_recovery_window.json or result.json; all original traces and probe_exit.txt are still preserved. Offline audit: ai/evidence/b1b_fault_closure_current_20261208/timeout_03/offline_audit.json.

## Classification

| Item | Result |
|---|---|
| preflight_04: owner, epoch, downstream readiness, explicit arm, zero-only | **PASS** |
| Supervisor stopped stale SAC candidate; Gazebo/odometry below 0,85 s | **PASS — offline replay of the main stop branch** |
| Entire timeout_03 run | **FAIL** — E-stop state missing from the assertion snapshot |
| Independent E-stop after fault: exact client-send → plugin → pose/odom | **BLOCKED / NOT VERIFIED** |
| Simulation-time recovery dwell after fault | **NOT RUN** in this pass |
| Subsequent PPO sensor-loss or another scenario | **NOT RUN**; stopped after FAIL |
| Historical watchdog 304,510 ms / publish 318,592 ms / rclpy RuntimeError | **UNRESOLVED** |
| Pytest, ROS builds after current edits | **NOT RUN** |

## Actions and limitations

The harness was fixed to wait a full **0,20 s simulation time** instead of assuming equivalent wall time; preflight_04 verified that version and PASS. However, timeout_03 failed before the recovery dwell branch, so the change has not been confirmed by integrated motion. No changes to watchdog 300 ms, stop 0,85 s, dwell 0,20 s, speed limits, QoS or the arm mechanism.

Gate 1 must remain closed until a separately approved cycle measures the abort service send time, E-stop callback, and pose/odometry state after E-stop; all new tests must use isolated sessions and stop at the first failure. No rerun in this pass.
