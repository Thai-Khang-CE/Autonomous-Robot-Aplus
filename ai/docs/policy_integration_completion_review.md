# B1b Gazebo Technical Completion Review

**Current decision as of 2026-12-08:** the integration/startup blocker has been cleared through 22 evidence-backed checks; 10/10 zero-only runs, bounded PPO/SAC/fault checks, and supervisor/bridge SIGSTOP and SIGKILL checks all passed within their stated scope. [Current gate status and raw evidence](policy_integration_gate_status.md). Full goal navigation/Stage C is not complete; the statuses and failures below are historical and have not been relabeled.


## Latest update - WSL clock and qualification remediation, 2026-12-08

**The runtime pre-arm blocker was cleared on the validated profile.** Windows QPC measurements found WSL MONOTONIC running 3.108% slow while Ubuntu timesyncd and Hyper-V implicit synchronization were both active. timesyncd was disabled and Hyper-V retained; clocksource, QoS, executor, and safety limits were unchanged. The final 866.735 s window had a rate error of +102.55 ppm. 10/10 zero-only runs passed on the same source fingerprint, with 1237 final commands all zero, a maximum lease age of 143.537 ms, and cooperative shutdown/complete traces with no forced kill.

Bounded arcs and the 0.8 s PPO/SAC checks produced real motion and passed their stop checks. The new correlated SAC E-stop stopped in 0.026012/0.053767 s; SAC inference timeout in 0.197447/0.241749 s; and PPO LiDAR loss in 0.289301/0.360209 s (Gazebo/odometry), all below 0.85 s, with no automatic re-arm. Current verification passed 430 pytest tests, 2 ROS package builds, 67 Python compilation checks, and diff-check. The watchdog remains at 300 ms, heartbeat at 250 ms, and stop limit at 0.85 s.

**The PASS scope is startup/bounded integration and the faults actually tested; B1b/Stage C as a whole is not complete.** The goal was not reached; longer runs/benchmarking were NOT RUN in this cycle. New supervisor/command-bridge SIGSTOP-from-nonzero checks passed: 0.311467/0.336671 s and 0.276607/0.337303 s, before the primary E-stop; there was no automatic re-arm. SIGSTOP is not described as SIGKILL termination. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED; their existing FAIL records have not been relabeled. Earlier BLOCKED/PASS decisions below are historical and tied to their run/fingerprint.

[Root configuration analysis, complete results table, limitations, and raw evidence](wsl_clock_rate_remediation.md) · [Auditable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Current update - shutdown and sender timer gap, 2026-12-08

**B1b remained BLOCKED due to the pre-arm runtime issue; shutdown passed 10/10 zero-only runs.** The Stop service was reused from the update thread for the validation model, pidfd was used to wait for server exit, and writer summary was required. All 1279 final commands in the batch were zero; maximum lease age was 149.276 ms; no forced kill occurred. Full regression passed 430 tests; 2 ROS package builds, py_compile, and diff-check passed. The initial regression setup failure is preserved.

The next PPO run FAILED before arming: watchdog age was 311.737 ms; there was a 314.861 ms interval with no publish call, a 323.198 ms timer gap, and the next publish took only 0.417 ms. All 376 observed final commands were zero and pose/targets did not change. SAC after the failure was NOT RUN. The no-arm diagnostic with native wait and `/proc` did not reproduce the delay; no runtime fix was proven. A healthy run is not used to erase the failure. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures, and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical and do not replace this update.


## Current update - validation handoff and shutdown

**The reliability gate remains BLOCKED.** The native warmup being placed after readiness and the arm-token fsync blocking the heartbeat were identified and fixed. The live-token build passed zero-only checks, and PPO/SAC 0.8 s runs both produced motion and stopped below 0.85 s. However, the new validation-world batch ended at **3 PASS / 1 FAIL / 6 NOT RUN**: Gazebo required SIGKILL and the writer summary was missing; the auditor did not accept the original runtime PASS. Acceptance now rejects this case instead of reporting PASS without evidence.

Current regression after the acceptance fix: **425 pytest PASS**; 2 ROS package builds, py_compile, and diff-check passed. Integration of the new finalization check has not been rerun; there is not yet a 10/10 result on the final validation profile. Cooperative shutdown from the update thread and zero-only verification must be reused before adding motion. [Cause, fix, all PASS/FAIL results, and raw evidence](prearm_handoff_latency_remediation.md). The sections below preserve history by fingerprint; old watchdog/publish/rclpy cases remain UNRESOLVED. There is no new Stage C benchmark.


## Current update - abort and fault recovery requalified

**PASS for the bounded smoke/fault gate on the tested fixture**: 10/10 independent zero-only sessions on the same fingerprint; 1,149 final commands were 0; maximum lease age was 165.674 ms < 300 ms; the longest abort-deadline-to-pose-E-stop interval was 33.636 ms. The new moving-stop check passed in 16.161/18.940 ms (Gazebo/odometry). SAC inference timeout stopped in 138.507/204.346 ms; PPO LiDAR loss stopped in 248.539/329.282 ms; both recovered input without re-arming or moving again. The 0.85 s stop threshold and 0.20 s simulation dwell remain unchanged.

The late-starting abort client was replaced with an independent native client prepared before arming, which records actual request boundaries and waits for sufficient post-latch data. timeout_03 still FAILED; the wrapper/validator failure and domain-233 batch are preserved and were not combined into a PASS. Details, limitations, and the 412-test regression: [independent abort verification](independent_abort_timing_verification.md). Raw summary: [current_evidence_audit.json](../evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/current_evidence_audit.json).

Historical watchdog 304.510 ms, publish 318.592 ms, and rclpy errors remain UNRESOLVED. The new results close the specific E-stop observation and fault-recovery blocker on the tested bounded configuration; they do not prove goal navigation or the Stage C benchmark is complete. The Stage C configuration has different Nav2/world load and must be verified separately. PASS/FAIL/BLOCKED decisions below are historical and should be read with their corresponding run/fingerprint.

## Preserved record from earlier runs

# B1b SAC timeout-fault verification

## Decision

**Gate B1b is currently BLOCKED / NOT REVERIFIED.** The zero-only preflight on the current fingerprint passed, but the following SAC timeout-fault run ended in FAIL before a complete result was saved. Offline replay confirms the primary stop branch (supervisor publishes zero when the candidate is stale) met the original stop limit; the independent E-stop branch was not fully measured with pose/odometry after latch. No further motion was run in this cycle.

Historical watchdog **304.510 ms**, publish **318.592 ms**, and rclpy subscription errors remain **UNRESOLVED**. No new result explains or erases those errors. Stage C navigation/benchmarking was not run.

## Configuration and source evidence

- Branch: feat/gazebo-policy-adapter; HEAD at the start of the run: 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.
- Run SAC: ai/evidence/b1b_fault_closure_current_20261208/timeout_03/.
- Harness fingerprint in run_config.json: verify_policy_navigation.py SHA-256 731d2198094c177e7990d15372b9bed657e82691e5b5451272800b911a5a3968.
- Existing SAC checkpoint, not modified or retrained: SHA-256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54.
- Supervisor/watchdog/Gazebo traces use CLOCK_MONOTONIC, boot ID 52dd9e54-ea03-480f-b64d-38c797ce6fe3, and clock epoch 0. Twist messages were not matched by their zero-valued payload.

## Timeline SAC timeout_03

| Event | Monotonic wall time | Time from fault |
|---|---:|---:|
| Policy fault SIGSTOP worker, epoch 0 | 21094.080059 s | 0 |
| Supervisor decides stale_command | 21094.372555 s | 292.5 ms |
| Supervisor zero publish returns | 21094.374575 s | 294.5 ms |
| ROS reader observes zero | 21094.374914 s | 294.9 ms |
| Gazebo confirms zero wheel targets | 21094.389126 s | 309.1 ms |
| Odometry confirms stopped state for dwell | 21094.445989 s | 365.9 ms |
| Last ground-truth sample in harness snapshot | 21095.384361 s | 1.304 s |
| Watchdog/plugin recorded estop_request | 21095.488382 s | 1,408 s |

Offline CSV reconstruction used the same criteria and constants as verify_stopping():

- Stop threshold: **0.85 s**; Gazebo **0.3091 s**, odometry **0.3659 s**.
- Maximum displacement after fault: **0.001659 m**, limit **0.04 m**.
- Maximum rotation: **0.005378 rad**, limit **0.03 rad**.
- Maximum watchdog command age after fault: **70.355 ms**, limit **300 ms**; watchdog expirations: **0**.
- Final nonzero commands after the first zero: **0**.

This is a PASS for the supervisor-stop branch in offline replay, **not a PASS for the entire run**.

## Cause of the integration FAIL

The run exited with code **1** at verify_policy_navigation.py:1085, where min(... emergency_stop ...) received an empty set. The harness waited a fixed wall-time interval, then froze the ground-truth list before the asynchronous abort service was recorded. The plugin recorded E-stop **104.0 ms after the last ground-truth sample**, so the assertion could not see that state.

The abort process started at 21093.669443 s, with a configured 0.90 s sleep (expected time 21094.569443 s); the plugin recorded estop_request at 21095.488382 s, **0.9189 s after the expected time**. The actual request-send time from the client CLI was not instrumented separately, so the difference cannot be attributed to shell scheduling, CLI startup, Gazebo Transport, or the plugin callback. This is an observed gap, not a causal diagnosis.

During cleanup, the harness called the service again, wrote fault_release.json, and resumed the worker after E-stop had latched. Cleanup actions do not replace pose/odometry evidence after E-stop. The run did not create fault_timeline.json, fault_recovery_start.json, fault_recovery_window.json, or result.json; all original traces and probe_exit.txt are retained. Offline audit: ai/evidence/b1b_fault_closure_current_20261208/timeout_03/offline_audit.json.

## Classification

| Item | Result |
|---|---|
| preflight_04: owner, epoch, downstream readiness, explicit arm, zero-only | **PASS** |
| Supervisor stops stale SAC candidate; Gazebo/odometry under 0.85 s | **PASS - offline replay of primary stop branch** |
| Entire timeout_03 run | **FAIL** - E-stop state missing from assertion snapshot |
| Independent E-stop after fault: exact client-send → plugin → pose/odom | **BLOCKED / NOT VERIFIED** |
| Simulation-time recovery dwell after fault | **NOT RUN** in this run |
| Next PPO sensor-loss run or another scenario | **NOT RUN**; stopped after FAIL |
| Historical watchdog 304,510 ms / publish 318,592 ms / rclpy RuntimeError | **UNRESOLVED** |
| Pytest and ROS builds after the current edits | **NOT RUN** |

## Actions and limitations

The harness was changed to wait for **0.20 s of simulation time** instead of assuming equivalent wall time; preflight_04 checked that version and passed. However, timeout_03 failed before the recovery-dwell branch, so the change has not been confirmed in an integrated motion run. Watchdog 300 ms, stop 0.85 s, dwell 0.20 s, speed limits, QoS, and arming mechanism were unchanged.

Keep Gate 1 closed until a separately approved cycle measures the abort-service request time, E-stop callback, and pose/odometry state after E-stop. Any new test must use an isolated session and stop on the first failure. No rerun was performed in this cycle.

> **Chronology note:** This report preserves FAIL runs and intermediate decisions as recorded. Older statements such as “B1b is not closed” reflect the status when that section was written. The [latest result and B1b closure decision](#latest-result-and-b1b-closure-decision) at the end is the current decision: a limited technical PASS on the fixture, not navigation acceptance or authorization to run Stage C.


**Current decision:** B1b PASS within the scope of bounded Gazebo motion. [Applicable results and limits](#latest-result-and-b1b-closure-decision).

**B1b had not closed because the latest pre-arm check FAILED.** Short motion, stop, worker-fault, and LiDAR-fault tests on the UDP loopback configuration passed in the runs listed below. The verification scope included readiness, publisher ownership, 1 arm per session, short SAC/PPO motion, correlated stops, an unresponsive worker, and LiDAR data loss. This record separates technical results on the tested configuration from administrative acceptance or authorization to run Stage C.

## Criteria and evidence

| Criterion | Status | Evidence |
| --- | --- | --- |
| Clock, epoch, ROS/Gazebo ownership, watchdog, shutdown fully traced | PASS | [10 zero-only sessions on the loopback configuration](../evidence/native_publish_wait_probe/loopback_qualification_02/qualification_summary.json). The latest preflight matched the fault-harness fingerprint, arm epoch 0, maximum command age 138.616 ms, and zero-only operation. |
| Motion pulse and stop test | PASS | [Loopback motion sequence](loopback_motion_acceptance.md). Stopping by Gazebo pose took 19.0 ms and by odometry 34.9 ms. |
| SAC within a window of at most 0.8 s | PASS | 0.780713 s. Stop in 17.4/27.6 ms; goal distance 0.800000 -> 0.793557 m; checkpoint SHA-256 verified. |
| PPO within a window of at most 0.8 s | PASS | 0.781063 s. Stop in 5.5/22.9 ms; goal distance 0.800000 -> 0.793617 m; checkpoint SHA-256 verified. |
| Emergency stop while policy is active | PASS | A correlated stop request was issued, the final command was zero, and pose was stationary before teardown in the 2 policy tests. The 0.85 s threshold was unchanged. |
| SAC worker unresponsive during motion | PASS | Stopped for `stale_command`. See fault measurements below. |
| PPO LiDAR data loss during motion | PASS | Stopped for `stale_feedback`. See fault measurements below. |
| Goal navigation, longer duration, and collision measurements | NOT RUN | The short tests checked progress toward a goal and stopping only. A longer navigation contract and fixed goal/collision criteria are needed. B48 expansion and benchmarking were outside this scope. |
| Specific causes of historical watchdog 304.510 ms and publish 318.592 ms | UNRESOLVED | Old traces are retained. A Fast DDS mutex-wait symptom from the same failure class was reproduced, and a supervisor shared-memory transport exclusion was tested. The exact cause of each historical event is not attributed without matching evidence. |
| Formal acceptance and benchmark publication | NOT RUN | No sourced checklist or corresponding approval is available. Smoke results do not establish goal-success or collision rates. |

## Fault checks on the loopback configuration

Each test used a verified original checkpoint and a DDS profile matching the fingerprint. After motion was observed, exactly one `SIGSTOP` was sent through pidfd to the SAC worker or PPO LiDAR bridge after validating PID, start time, and identity. The command bridge and supervisor were not stopped. Freshness handling drove output to zero. The stopped process was continued only after the downstream stop had latched, to close the session. The system retained an independent Gazebo abort, a 300 ms watchdog, and a 0.85 s stop criterion.

| Test | Arm to fault (ms) | Gazebo / odometry stop after fault (ms) | Maximum watchdog command age (ms) | Fallback abort latch after fault (ms) |
| --- | ---: | ---: | ---: | ---: |
| SAC worker hung | 418,2 | 165,7 / 173,5 | 137,656 | 1059,0 |
| PPO LiDAR interruption | 286.7 | 97.3 / 115.0 | 117.805 | 1150.7 |

The 2 sessions verified that the supervisor selected command 0 for the correct reason, command 0 was observed on ROS, Gazebo pose and odometry were stationary before the fallback abort latched, there were 0 expiries or re-arms, each process had a complete trace, and Gazebo exited cleanly. Stopping onset is the start of the stationary state confirmed over a 0.20 s simulation-time window. Original evidence is in [ai/evidence/b1b_fault_closure](../evidence/b1b_fault_closure/).

**Limitation for a Stage C pilot:** the abort process was created before arming and scheduled to *start the command* after 0.90 s. The measured latch occurred about 1.477 s after arm for SAC and 1.437 s for PPO, including CLI startup and discovery. The 0.90 s value is not a guaranteed latch deadline. These tests passed because freshness handling stopped the robot before the fallback. Before a longer pilot, define and measure abort latency to the actual latch, not from CLI start.

The failed SAC run with mixed traces is preserved separately; the full rerun passed. Historical failures remain unchanged. Do not infer completed navigation or permission to run Stage C from this record alone.

[Checklist Stage C-SIM](navigation_benchmark_checklist.md)

## Extended check after process recovery

**FAIL before arming in the run with the recovery check.** The new harness preflight passed. When the SAC worker started in the next run, the watchdog recorded `watchdog_expired` at command age 300.092 ms. The harness rejected arming, all final commands were 0, and no SIGSTOP was sent. Actual recovery verification and the corresponding PPO session were NOT RUN. The 2 fault tests in the table above remain PASS for the runs in which they were performed; those results do not erase the later failure.

The traces share a boot and `CLOCK_MONOTONIC`. During the 315.653 ms bridge-callback gap, the supervisor completed 6 publishes, each taking no more than 0.371 ms in the recorded interval. The Gazebo clock continued to advance. The bridge thread accumulated only 0.273 ms CPU between the previous callback end and the next callback start. The next callback came 14.961 ms after expiry. Evidence is insufficient to distinguish DDS non-delivery from executor contention or waiting inside a library. This differs from the observation where the supervisor `publish()` call itself was blocked in Fast DDS. See the [aligned raw timeline](../evidence/b1b_fault_closure/with_recovery/timeout/causal_timeline.json).

**Latest decision: B1b is not closed.** Retain PASS for the short sequence and completed fault tests. Retain FAIL for the latest pre-arm run. Offline Stage C work may proceed, but a motion pilot has not cleared the B1b gate.

The no-arm follow-up diagnostic did not capture a stack during the active gap. A 300.682 ms watchdog expiry occurred during teardown, 311.072 ms after supervisor shutdown began. This is separate from the pre-arm failure. See `bridge_worker_start_no_arm/`.

Final regression: 210 pytest PASS, 2 ROS package builds PASS, py_compile PASS, and git diff --check PASS. Git: `feat/gazebo-policy-adapter` at `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. See `final_status.json` for the exact file list.

The new failure and checklist were sent to the project chat. The review agreed to keep the gate closed and focus the next test on the bridge: separate DDS arrival/take, executor scheduling, callback entry/exit, and Gazebo forwarding in a session that is not armed. This opinion does not replace trace evidence or an acceptance decision.

<a id="kết-quả-mới-nhất-và-quyết-định-đóng-b1b"></a>
## Latest result and B1b closure decision

**PASS for the authorized B1b scope on an isolated Gazebo fixture.** On the final matching fingerprint, **10/10** zero-only runs passed; the oldest watchdog status at arm was **13.182 ms** and maximum lease age was **148.853 ms** against the **300 ms** limit. SAC and PPO were started separately while disarmed; each worker emitted 17 candidates and all final commands were zero. [Summary with fingerprint, checkpoint SHA-256 values, and each result](../evidence/b1b_command_bridge_isolation/completion_summary.json)

| Test on final configuration | Result | Stop by Gazebo pose / odometry | Observation |
| --- | --- | --- | --- |
| Bounded arc | PASS | 17.8 / 37.0 ms | Actual displacement and correlated emergency stop |
| SAC | PASS | 18.2 / 54.9 ms | 0.781 s active; goal distance 0.8000 -> 0.7959 m |
| PPO | PASS | 18.7 / 39.8 ms | 0.782 s active; goal distance 0.8000 -> 0.7939 m |
| SAC worker stopped and resumed | PASS | 257.1 / 265.6 ms | Stopped for `stale_command`; 27 final commands were 0 after resume; observed residual displacement and angle were 0 |
| PPO LiDAR loss and recovery | PASS | 254.3 / 264.2 ms | Stopped for `stale_feedback`; 27 final commands were 0 after resume; observed residual displacement and angle were 0 |

All stop tests used the **0.85 s** threshold and **0.20 s** simulation-time stationary-confirmation window. The 2 fault tests stopped through freshness handling before the independent abort latched. Fallback latches occurred **1.035 s** and **1.061 s** after fault in those specific sessions. Those are measured fallback times for those runs; longer pilots need their own latency contract. Evidence includes raw stop events, ROS candidate/applied-command traces, LiDAR, odometry, Gazebo pose, and process lifecycle. [Arc, SAC, PPO, and fault-recovery records](../evidence/b1b_command_bridge_isolation/startup_logging_motion/)

- **Final regression PASS.** 215 pytest tests, 2 ROS package builds, `py_compile`, Xacro checks at 20/10 Hz, and `git diff --check` all exited 0. One Axes3D warning remains from the 2D rendering test. [Logs and exit codes](../evidence/b1b_command_bridge_isolation/regression_final_review/)
- **Historical FAIL results are preserved.** They include watchdog expirations at 304.510 ms, 300.092 ms, 300.580 ms, and 302.002 ms; clock errors; worker initialization failures; and a PPO observation of a ROS command still queued after the source had sent zero. These runs were not counted in the final PASS sequence. [Timeline analysis and changes](command_bridge_isolation_verification.md)
- **UNRESOLVED.** The exact causes of the 304.510 ms expiration, 318.592 ms publish, and rclpy subscription RuntimeError remain unknown because corresponding traces are unavailable. The specific timing cause inside the logger for the first timer occurrence has also not yet been broken down. Current evidence supports only limited technical closure on the verified fixture.
- **NOT RUN.** Goal navigation, longer pilots, benchmarking, benchmark contact/collision measurement, and hardware verification. Neither PPO nor SAC reached the goal in the current tests.
- **BLOCKED by authorization scope.** Stage C-SIM motion awaits a specification, pilot criteria, and formal authorization. Offline preparation may begin. [Stage C-SIM checklist](navigation_benchmark_checklist.md)

Git remains on `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. The report and changes were retained locally. [Git status](../evidence/b1b_command_bridge_isolation/final_git_status.txt) · [Diff stat](../evidence/b1b_command_bridge_isolation/final_git_diff_stat.txt)



## Addendum — Stage C entry evidence, 2026-12-07

The earlier PASS table is retained as historical evidence for its isolated fixture fingerprint and bounded test scope. It is not a universal clearance for the current Stage C runtime. The current D3D12 Stage C qualification measured direct Gazebo /lidar source scan gaps up to 393 ms against the unchanged 300 ms freshness limit; the 40 Hz and 2 ms physics candidates triggered simulator_stalled. A zero-only run also failed on stale scan. No policy goal-navigation benchmark was run. Current Stage C motion gate is BLOCKED pending a verified simulator/sensor-cadence fix. See stage_c_execution_status.md. These later failures do not erase the earlier fixture passes or establish the cause of the historical 304.510 ms command lease expiry.


## Addendum — current bounded SAC requalification (2026-12-08)

A later isolated check confirmed the native arm-client correction under the current recorded setup. Positive/negative arcs and a single SAC window of 0.500 s passed actual motion and stop checks. SAC generated current-epoch commands that the supervisor forwarded, produced 0.733 mm Gazebo displacement and +0.003315 rad yaw, and stopped in 8.823 ms (Gazebo) / 145.215 ms (odometry). It did not reach its goal; the final distance was slightly greater than the initial distance. This supports only a bounded motion/stop PASS, not navigation success or Stage C authorization. The previous CLI-delay run remains FAIL, the malformed 62-character hash attempt remains a preserved preflight rejection, and historical watchdog/publish/rclpy failures remain unresolved. Full evidence: [bounded policy-motion requalification](bounded_policy_motion_qualification_2026-12-08.md).


## Latest update - PPO 0.8 s and post-stop harness (2026-12-08)

A bounded 0.8 s PPO run on the current fingerprint was recorded as **FAIL** because the old assertion required Gazebo wheel targets to be zero immediately after the terminal trigger. The raw trace had one nonzero target sample at +3.415 ms source time; the supervisor detected stop at +4.878 ms, zero publish returned at +5.079 ms, watchdog receive occurred at +5.725 ms, and targets were zero at +23.423 ms. Offline reanalysis with the existing verify_stopping() confirmed Gazebo/odometry stopping at 23.423/19.319 ms, no nonzero final command after the deadline, and no reactivation. The harness assertion was corrected to use the original 0.85 s stop limit and check that the latch does not reactivate. **No motion rerun was performed** in this cycle. Therefore the original run is not relabeled: integrated PPO 0.8 s after the fix is **NOT RUN**, and its completion gate remains **BLOCKED/NOT REVERIFIED**. Earlier bounded SAC/PPO runs and historical failures are retained; causes of watchdog 304.510 ms, publish 318.592 ms, and rclpy._take_subscription remain **UNRESOLVED**. Details and trace: [focused report](ppo_stop_harness_correction_2026-12-08.md), [offline JSON](../evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.json).
