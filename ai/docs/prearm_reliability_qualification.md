# Startup and Pre-arm Qualification Results

**Current decision 2026-12-08:** the integration/startup blocker has been cleared according to 22 evidence-backed checks; 10/10 zero-only, bounded PPO/SAC/fault, supervisor/bridge SIGSTOP and SIGKILL checks passed within their stated scope. [Current gate status and raw evidence](policy_integration_gate_status.md). Full goal navigation/Stage C is incomplete; the states and failures below are historical and have not been relabeled.


## Latest update — WSL clock and corrected qualification, 2026-12-08

**The runtime pre-arm blocker has been cleared on the qualified profile.** Windows QPC measurement found WSL MONOTONIC running 3.108% slow when Ubuntu timesyncd and implicit Hyper-V synchronization were active simultaneously. timesyncd was disabled; Hyper-V was retained; clocksource/QoS/executor/safety limits were not changed. The final 866.735s window had a rate error of +102.55ppm. 10/10 zero-only runs PASSed on the same source fingerprint; all 1237 final commands were zero; maximum lease age was 143.537ms; cooperative shutdown and traces were complete, with no forced kill.

Bounded arc and 0.8s PPO/SAC tests produced real movement and passed stop checks. Newly correlated SAC E-stop stops were .026012/.053767s; SAC inference timeout stops were .197447/.241749s; PPO LiDAR-loss stops were .289301/.360209s (Gazebo/odometry); all were below .85s, with no automatic re-arm. Current regression: 430 pytest, 2 ROS package builds, 67 Python compile checks, and diff-check PASS. The 300ms watchdog, 250ms heartbeat, and .85s stop threshold are unchanged.

**PASS scope is startup/bounded integration and the tested faults; the entire B1b/Stage C work is not complete.** The goal was not reached; longer runs/benchmark were NOT RUN in this turn. New supervisor/command-bridge SIGSTOP fallback tests from nonzero motion PASSed: .311467/.336671s and .276607/.337303s, before the primary E-stop; no automatic re-arm. SIGSTOP is not described as SIGKILL termination. Historical 304.510 ms/318.592 ms/rclpy issues remain UNRESOLVED; their existing FAIL records have not been relabeled. Earlier BLOCKED/PASS decisions below are historical and tied to their runs/fingerprints.

[Root configuration analysis, complete results table, limitations and raw evidence](wsl_clock_rate_remediation.md) · [Verifiable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Current update — shutdown and sender timer gap, 2026-12-08

**B1b remains BLOCKED due to pre-arm runtime behavior; shutdown passed 10/10 zero-only runs.** Stop from the update thread was reused for the validation model, pidfd waited for server exit, and a writer summary was made mandatory. All 1279 final commands in the batch were zero; maximum lease age was 149.276ms; no forced kill occurred. Full regression 430 PASS, two ROS package builds/py_compile/diff-check PASS; the first regression setup failure is preserved.

The next PPO run FAILed before arm: watchdog 311.737ms; publish was not called for 314.861ms, timer gap was 323.198ms; the next publish took only 0.417ms. All 376 observed final commands were zero and pose/targets did not change. SAC after the failure was NOT RUN. Diagnosis with native wait and `/proc` without arming did not reproduce the delay; no runtime fix was proven, and a healthy run was not used to erase the failure. Historical 304.510ms/318.592ms/rclpy issues remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical and do not replace this update.


**FAIL and Gate 1 BLOCKED.** One independent run was attempted after the freshness fix, strict_1, and testing stopped at the first failure. Result: 0/1 PASS, 1/1 FAIL. Runs 2–10 were NOT RUN.

## New failure timeline

Same boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf. Watchdog PID 719, bridge PID 721, supervisor PID 863. Expiration occurred at monotonic 1514,116673479 s with command age 300,506 ms, simulation time 1,583 s, epoch 0. Last refresh was at 1513,816143472 s. The watchdog remained at zero and arm had never been accepted.

Supervisor publish sequence 5 was called at 1513,859777403 s and returned at 1514,178369309 s. Time spent inside the publish call was 318,592 ms. The interval between publish returns was 367,364 ms. The bridge callback interval spanning the expiration was 365,655 ms, and the Gazebo Publish-return interval was 365,096 ms. The corresponding timer interval was 320,810 ms. This is a directly observed gap on the supervisor publish and bridge sides, before the watchdog timeout. There is insufficient scheduler/native-stack tracing to distinguish blocking inside the publish implementation from process descheduling. Twist has no cross-process message ID to associate sequence 5 exactly with a bridge message.

All 478 bridge callbacks had six contiguous timing markers, and every Gazebo Publish returned true. Watchdog local event sequence had no gaps. All 478 supervisor publish calls were zero; the CSV observer recorded 6 zeros and no nonzero commands; watchdog status never had `wheel_targets_zero=false`. The final owner snapshot showed the sole command owner as `command_safety_supervisor`, and the candidate owner as `probe`. Before arm, each Gazebo publisher branch had one owner. No post-stop snapshot was verified because this run failed before an explicit stop event.

The sole arm request occurred after expiration and was rejected. Gazebo cleanup was escalated by the launch process from SIGINT to SIGTERM after 5 seconds; the complete launch.log was retained. Cleanup is not counted as a lifecycle PASS. This failure occurred in the pre-arm window, not as an expected expiration after an explicit stop.

## Verification

| Item | Result |
|---|---|
| Stale source-status test before fix | FAIL reproduced in before_fix.log |
| Six regression cases and all pytest after fix | PASS, 155 tests, one matplotlib warning |
| Two ROS package builds | PASS, exit 0 |
| py_compile and git diff --check | PASS, exit 0 |
| Zero-only strict_1 pre-arm | FAIL, expired at age 300,506 ms and arm was rejected |
| Fail-closed command values | PASS on the recorded traces; every command was zero |
| Valid explicit arm on the fixed Gazebo build | NOT RUN to successful state |
| End-to-end reset/re-arm on the fixed build | NOT RUN |
| Qualification runs 2–10 | NOT RUN after the first failure |
| Gate 1 and 10/10 reliability | BLOCKED |
| SAC/PPO motion, training, benchmark | NOT RUN |

Reproduction commands are in `ai/evidence/startup_readiness/qualify.sh` and `regression.sh`. The qualifier ran strict_1 in domain 79, `GZ_PARTITION=robot_aplus_qualification_bridge_strict_1`, with the bridge overlay. `before_fix.log`, outcomes, `failure_analysis.txt`, `strict_1/`, and `regression.exit` preserve the evidence. Only the current checkout's new regression result of 155 PASS is used. The older baseline result of 149 PASS is preserved.

## Historical evidence

`instrumentation_zero_4` had 93 completed publishes before stop, 93 receives/refreshes, and 306 publishes after stop. The watchdog return before the trace following the latch explains the count boundary. `policy_checked_10` with age 304,510 ms remains FAIL and its root cause remains UNRESOLVED. The newer run observed a publication gap but has not proven that it shares the earlier failure's cause.

## Gate decision

Keep Gate 1 BLOCKED. Source-status freshness was corrected according to test evidence, but runtime reliability did not meet acceptance. No speculative scheduling fix or retry was added. No local commit was created because runtime verification did not pass. HEAD is 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158 on feat/gazebo-policy-adapter; the working tree retains earlier and current changes. See git-status.txt and git-diff-stat.txt in the startup_readiness evidence.

## CPU and wall-time diagnostic cycle

See runtime_latency_analysis.md and ai/evidence/runtime_latency. Wording about the bridge in the old startup failure was corrected. 365,655 ms is the interval between callback entries; the following callback itself took only 0,111 ms. The new cycle had two instrumentation fixtures and one strict zero-only PASS, with explicit arm accepted using downstream status about 23,464 ms old. Maximum strict lease age was 206,277 ms. 155 pytest and two ROS builds PASSed on the current code. The old runtime cause and historical 304,510 ms expiration remain UNRESOLVED. Gate 1 is BLOCKED for motion; the separate 10-run sequence was NOT RUN. No runtime correction has been applied.

## Final scheduling diagnosis

See focused_scheduling_diagnosis.md and ai/evidence/scheduling_diagnosis. One strict zero-only run FAILed at the owner snapshot because the node name was unknown, before arm. Testing stopped; no retry was made. The watchdog expired after abort/cleanup, about 301,222 ms after the last publish return, while wheel targets remained zero. No large publish latency was observed in this run. The scheduler trace's local PID filter did not match the kernel TID in WSL; the namespace probe confirmed local PID 519 versus kernel PID 14527. Therefore the trace could not distinguish scheduler wait, middleware blocking, or GIL contention. The old root cause remains UNRESOLVED. Reset/re-arm was NOT RUN after the gate failure. Current results: 155 pytest, two ROS builds, py_compile, and diff-check PASS. Gate 1 is BLOCKED.

## Owner/PID focused verification

See command_owner_identity_analysis.md, pid_namespace_trace_verification.md, and owner_prearm_acceptance.md. Unknown metadata was reproduced for 73,440 ms in the fixture with the same native GID. The new gate remains fail-closed and requires stable GID/process lifecycle/name. Controlled TID mapping PASSed. Integrated strict run FAILed before publisher creation because of a diagnostic marker PermissionError; the marker was removed from the constructor and testing stopped. 157 pytest, two ROS builds, and syntax/diff checks PASS on the final code. Gate 1 is BLOCKED; historical latency remains UNRESOLVED; 10-run qualification was NOT RUN.

## 10-run zero-only qualification started

Run_01 harness PASSed and its raw logs show a safe 1 s armed zero-only window, but acceptance was BLOCKED because the watchdog trace drop summary and clean Gazebo exit evidence were missing. The validator's initial post-arm classification was corrected according to the source contract, and the raw old FAIL was retained. The new validation still FAILed for completeness. Run_02–10 were NOT RUN. See prearm_10_run_qualification.md, prearm_qualification_decision.md, and ai/evidence/prearm_qualification. Historical latency remains UNRESOLVED. Current results: 157 pytest and two ROS builds PASS.


## New attempt after evidence-finalization instrumentation

See evidence_finalization_verification.md and ai/evidence/prearm_qualification_finalized. A separate fixture-finalization check PASSed; the new frozen attempt had run_01 PASS, run_02 FAIL for acceptance/lifecycle, and run_03–10 NOT RUN. Run_02 armed zero-only once, maximum lease age 140,857 ms, 438 publish calls/returns were zero, and no expiry was recorded; however, the launch wrapper exited 2 while Gazebo remained alive, and the watchdog summary was missing. The sequence stopped; no retry was made. Gate 1 is BLOCKED; 10/10 PASS was not achieved.

Original launch/server logs and process identities were saved, and the run_02 Gazebo orphan was cleaned up separately. The helper bug that waited only for the leader was confirmed and corrected offline to wait for the entire active group; forced termination still FAILs the clean-exit contract. Child-process survival after parent exit PASSed. Current regression: 161 pytest PASS, two ROS builds, py_compile, and diff-check PASS; commands and exit codes are in ai/evidence/cleanup_group_recovery. This fix has not been rerun in integration; run_02 has not been relabeled or combined with another attempt. Historical 304,510/318,592 ms values remain UNRESOLVED; the Gazebo shutdown cause is unknown. No commit, push/merge, or motion.


## No-command runtime shutdown probe after the request to continue

See shutdown_runtime_verification.md and ai/evidence/shutdown_runtime_diagnosis. Two probes without a supervisor/arm/velocity publisher verified Gazebo/watchdog shutdown and group cleanup. Public launch events in probe 02 also recorded robot_state_publisher exit -2 after teardown. The harness summary PASS is insufficient for strict clean-exit acceptance: independent review recorded FAIL and stopped further Gazebo runs. No pre-arm watchdog fault or nonzero command occurred. Gate 1 is BLOCKED; new qualification and motion were NOT RUN. Current-turn results: 161 pytest, two ROS builds, py_compile, and diff-check PASS. Historical latency and Gazebo hang/code 2 remain UNRESOLVED; no production code or historical evidence was modified in that turn.


## Verified single shutdown-owner correction

See shutdown_owner_verification.md and ai/evidence/rsp_signal_diagnosis. Native RSP evidence showed that group SIGINT created three delivery paths (harness, timeout, ROS CLI), while the leader had only one. The harness was corrected to use pidfd_send_signal on the verified CLI child, retaining the GNU timeout/group fallback and all safety limits. 168 pytest, two ROS builds, the native single-delivery proof, and independent fallback PASSed. One strict zero-only integration on the real configuration PASSed, with maximum lease age at receive 128,815 ms; all commands were zero, correlated stop passed, trace drop count was 0, and all children exited cleanly. The initial prefix-configuration error is preserved separately; it was rejected before ROS/Gazebo, and no runtime retry occurred. Historical failures remain UNRESOLVED. A 10/10 qualification and motion on this corrected build had not been run at the time of this review.

## Update: cleanup failure after SIGINT

A separate next qualification attempt, `ai/evidence/prearm_shutdown_owner_qualification`, has `run_01 FAIL`; runs 02–10 were NOT RUN under the stop-on-first-failure rule. The supervisor was explicitly armed in zero-only mode and received a correlated stop acknowledgment before teardown. Watchdog maximum receive/lease age was 109.191 ms, with no expiry recorded; however, the supervisor exited 1 and `supervisor.jsonl.summary.json` was missing.

The specific cause in the log: `KeyboardInterrupt` occurred in executor spin; final cleanup called `_publish(Velocity())` after `rclpy.ok()` but before publish, when the ROS node context was invalid; `count_publishers()` raised `RCLError`, so input/trace closure and node destruction were skipped. An offline fix in main avoids ROS API calls in the KeyboardInterrupt branch and nests cleanup in `finally`; unexpected errors are not caught and ignored. Seven new fault-injection tests PASSed. Current full regression: 175 pytest, two package builds, py_compile, and diff-check PASS. ROS/Gazebo has not been rerun after the fix; this is not claimed as a post-fix integration PASS.

Gate 1 remains BLOCKED; no qualification retry, reset/re-arm, moving-stop, or PPO/SAC run. Historical watchdog expiration and publish latency remain UNRESOLVED.

## Integration after the supervisor cleanup correction

A separate corrected-prefix attempt ran run_01 in zero-only mode on the new cleanup code. Supervisor exit was 0 and the Python writer completed all 1937 events with dropped=0; therefore, the supervisor cleanup path after SIGINT has integration evidence. All 472 final publish pairs were zero; the watchdog observed 114 receives and 114 refreshes, maximum lease/command age 124.050 ms <300 ms, with no expiry recorded; a correlated stop was received/acknowledged.

However, run acceptance **FAILed** because the Gazebo server did not shut down cleanly: after SIGINT/SIGTERM, launch did not finish within the existing grace period, and the harness sent SIGKILL; launcher returned -9 and the watchdog plugin emitted no summary. Run_02–run_10 were NOT RUN. The 300 ms watchdog, 0.85 s emergency stop, grace period, and criteria were not changed. Preflight qualification did not achieve 10/10; Gate 1 is BLOCKED. Logs: `ai/evidence/postfix_shutdown_qualification_guarded/run_01/`; the old runner-prefix rejection remains separately in `ai/evidence/postfix_shutdown_qualification/run_01/`.


## Current qualification after parser fix

A new attempt, manifest `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`, completed 10/10 strict zero-only preflights PASS. Maximum lease age was 146.845 ms; maximum source watchdog-status age was 32.165 ms; minimum stable owner-metadata interval was 100.730 ms. Each run used explicit arm/stop in the current epoch, a zero-only observation window of at least 1 s, zero-valued final `/cmd_vel` rows, valid trace summaries/drop counts, and clean Gazebo shutdown. Raw files and outcomes: `../evidence/prearm_zero_only_qualification_domain_correction_2026-12-06/`.

An intermediate batch had run_03 FAIL because ROS_DOMAIN_ID=233 exceeded the CycloneDDS threshold and stopped before arm; it is preserved at `../evidence/prearm_zero_only_qualification_clock_parser_2026-12-06/`. That batch was not combined with the corrected batch.

The zero-only gate is **PASS**; the Stage B1b policy-motion gate has not passed: SAC emitted nonzero candidates, but the supervisor output only zeros and there was no motion; runtime traceback `rclpy._take_subscription` occurred in both supervisor and worker. No retry or PPO run was attempted after the failure.


## Cooperative shutdown remediation and current qualification

Trace take-22100.jsonl correlates SIGINT with a native `/tf` take in the same process/thread and monotonic domain: take began at 64584142668516 ns, SIGINT arrived at 64584142741462 ns, and RuntimeError occurred at 64584143354988 ns. The cooperative handler corrects the shutdown path and does not suppress RuntimeError. All three disarmed worker-readiness runs after the fix exited cleanly (exit 0), each with 8 zero candidates and no new take-exception trace.

Strict zero-only post-fix: `zero_cooperative_01`, `zero_postfix_02`, and `zero_postfix_03` fully PASSed arm/zero observation/stop/trace/clean-shutdown checks. `zero_postfix_04` passed preflight safety assertions, but the Gazebo server did not exit after SIGINT/SIGTERM within the existing grace period; the launcher was SIGKILLed, returned -9, and lacked a watchdog trace summary. Because completion evidence was incomplete, run 4 is FAIL/INCOMPLETE for acceptance; qualification stopped after 3 clean PASS runs, and runs 5–10 were NOT RUN. This was not watchdog expiry during the armed window, and no nonzero final command occurred.

The SIGINT/take root cause was remediated with high confidence, but the internal mechanism lacks native proof. The cause of the Gazebo shutdown stall is undetermined. Historical 304,510 ms expiry/318,592 ms publish remain UNRESOLVED. The policy-motion Gate 1 remains BLOCKED. Regression on the same current code: 192 pytest PASS, 2 ROS builds PASS, py_compile and diff-check PASS. Raw details: ai/evidence/supervisor_candidate_recovery/; no commit/push/merge/main/Overleaf changes were made.

## Diagnostic shutdown in zero-only mode — not counted in qualification

One diagnostic run completed with exit 0 on 2026-12-06 at ai/evidence/supervisor_candidate_recovery/zero_shutdown_diag_01/simulation_run_01. It used explicit arm, a 1.001607 s zero window, 68 final command rows all zero, maximum watchdog command age 120.766 ms <300 ms, and no expiry; correlated stop was received and wheel targets were zero. Plugin and supervisor summaries were complete; Gazebo exited within the 7 s grace period without SIGKILL.

This is NOT a qualification run and does not replace any historical PASS/FAIL. `zero_postfix_04` remains unchanged. The stall did not recur, but its root cause remains UNRESOLVED. Gate 1 is BLOCKED; a new qualification and PPO/SAC motion were NOT RUN.

Two earlier setup invocations are preserved and classified SETUP FAILED — PRE-ROS; they created no ROS/Gazebo processes and do not count as runs. See ai/evidence/supervisor_candidate_recovery/zero_shutdown_diag_01/setup_attempts.md.

## Qualification with Gazebo service teardown

The `prearm_native_shutdown_qualification` batch stopped at run 1. At decision 159, odometry was 6,700 s, ROS clock 6,699 s, and scan 6,600 s. Output was zero. Sampling was corrected to select the newest odometry sample whose timestamp did not exceed the clock and which had TF at the same time. The original receive timestamps were retained to check freshness.

The `prearm_clock_eligible_odometry` batch had 1 PASS and 1 FAIL. Run 2 captured the native Gazebo server stack before SIGKILL. Details are in gazebo_shutdown_lifecycle_analysis.md. A requirement was added to stop the server after correlated zero stop, verify its PID, and wait for exit within the total 7 s teardown budget. Regression: 193 passed, one Axes3D warning. Fault injection confirms that when the request to stop the server fails, the harness cleans up the child and returns an error.

The `prearm_cooperative_server_stop` batch had 5 PASS, 1 FAIL before arm, and runs 7–10 NOT RUN. Run 6 did not reach the cooperative teardown path after correlated stop. In the same boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf, supervisor PID/TID 37297 sequence 54 ran from 74324.716882760 to 74325.023936945, i.e. 307,054 ms elapsed and 0,495 ms thread CPU. The bridge had no new callback from 74324.668436241 to 74325.023208269. The watchdog recorded expiry at 74324.970258849 and command age 301,136 ms. Two `resources.jsonl` records ended at 74324.803493761 and 74324.931600513 and show the same futex_do_wait and same schedstat. Sampling was sequential. No native supervisor stack was captured in these two samples. The lock owner and causal relation to the older incident are unknown. Gate 1 is BLOCKED. Data: ai/evidence/prearm_cooperative_server_stop/run_06, the batch outcomes.json, and regression.log.


## Update: trace-writer mutex — 2026-12-06

Fault injection proved one instrumentation bug: `Queue.put_nowait` still acquires a mutex in a blocking manner. When another thread held the mutex, `trace_event` did not return for 500 ms. The pre-fix test FAILed; two other tests PASSed. This verifies a logger defect, not the cause of the historical 304.510 ms watchdog event.

Minimal fix: the producer acquires the mutex with `blocking=False`; if it is busy or the queue is full, increment `dropped` and discard the record. The producer does not wait for the writer or write to disk. Missing traces still fail evidence-completeness acceptance. GIL and OS scheduling can still delay the thread; the fix does not provide real-time guarantees.

The old `cmd_vel_publish_call` timestamp was taken before enqueue; the interval through `publish_return` included initial enqueue and the beginning of final tracing. Therefore, the former 318.592 ms/305.030 ms values are trace-bounded intervals and cannot be attributed entirely to native ROS publish. New source records `publish_started_ns`/`publish_finished_ns` and CPU-time immediately around the actual publish, after the first trace and before the final trace. The old evidence is preserved.

Current verification: 208 pytest PASS; `robot_aplus_description` and `robot_aplus_simulation` builds PASS; py_compile and `git diff --check` PASS, all exit codes 0. Three new tests cover mutex contention, full queue, and normal event preservation. Runtime `zero_run_01` PASS: 485 zero call/return pairs, 116 receive/refresh pairs, max lease age 133.296 ms, no expiry, explicit arm epoch 0, validated owner, correlated stop `preflight-43425`, completed trace dropped=0. Maximum actual publish was 2.029874 ms; maximum call-trace overhead was 0.283729 ms; maximum return-trace overhead was 0.256874 ms. All 66 observed final Twist rows were zero; downstream after stop reported `wheel_targets_zero=true`. No motion was run.

Observer had one proc-read error at the lifecycle tail; raw evidence is preserved, and proc samples are not considered complete through teardown. The native stack trigger did not occur. Differences between runs are insufficient to prove a latency reduction caused by the logger fix because the stall did not recur in the control baseline.

Historical latency cause: UNRESOLVED. Overall B1b: BLOCKED, policy-motion acceptance not achieved. A new 10-run qualification after the logger fix has not been run. Run_02/03 before the fix and `zero_run_01` after the fix are independent measurements and are not combined into one qualification. Next step: verify the candidate path in a zero-only fixture and capture direct-publish/native-stack evidence if the stall recurs; do not infer a lock owner from futex or low CPU alone.

Evidence: ai/evidence/trace_queue_contention/ contains before_fix.log, after_fix.log, regression.sh, pytest.log, colcon.log, exit_codes.txt, zero_run_01/, analysis_zero_run_01.json, direct_publish_timing.csv, direct_publish_summary.json, source_manifest.json, git-status.txt, git-diff-stat.txt, and tracked-changes.patch. Watchdog threshold 300 ms and stop threshold 0.85 s remain unchanged. No commit/push/merge or changes to main/Overleaf/checkpoints.


## Qualification after logger fix: stopped at run_08

Separate attempt `trace_queue_zero_qualification`, manifest 4e37bdc8cb1b081dd493c8f711161e3c7276823404bc8bcd40099b393a44a5f9: run_01–07 PASS; run_08 FAILed before arm; run_09–10 were NOT RUN. The batch stopped at the first failure and did not retry. Raw outcome and original limits are preserved.

Stronger evidence than the old trace: actual publish sequence 67 started at 82667346028887 ns, ended at 82667640398355 ns, elapsed 294.369468 ms; thread CPU was 0.466975 ms. Watchdog expired at 82667600855484 ns with command age 300.924 ms, inside the actual publish call. Trace dropped=0/completed=true. The supervisor rejected arm because downstream state was expired; every publish was zero. No native stack or proc sampler by TID was captured in this batch; the lock or distinction between blocking and scheduling at this specific event remains unknown.

The queue correction did not eliminate publish delay: the logger bug was confirmed by fault injection but is not considered the solution to the historical timeout. This is a new reproduction of an actual publish stall with timestamps separated from logger timing. The historical run is not retroactively assigned this root cause. B1b is BLOCKED. The next diagnostic step needs to capture a native stack during publish in an isolated ROS zero-only fixture before resuming Gazebo qualification. No motion was run.

Evidence: ai/evidence/trace_queue_zero_qualification/outcomes.json, runs.csv, failure_timeline.json, run_08/, and frozen_manifest.json. Regression source remains 208 pytest PASS / two package builds PASS; source and tracked diff were frozen and unchanged during the batch.


## Queue-delivery correction and disarmed verification — 2026-12-06

Queue tracing was changed from mutex-backed `queue.Queue` to a bounded adapter over CPython `SimpleQueue`: a capacity token limits it to 8192 records, shutdown sentinel has a reserved slot, and the writer returns capacity when it receives a record. The producer uses `SimpleQueue.get_nowait/put`; it does not call `Queue.mutex` or private API `_put`. When capacity is truly exhausted, drops are counted and acceptance still fails. Shutdown does not erase pending records. Tests with concurrent producers and an active writer check per-producer FIFO order, no loss, counted overflow, and record preservation on close.

Current source verification: 209 pytest PASS; two ROS package builds PASS; py_compile and `git diff --check` PASS. All exit codes are in `ai/evidence/trace_queue_delivery/exit_codes.txt`.

Actual full-stack disarmed runs:

| Run | Publish zero | max actual publish | Dropped | arm | Result |
|---|---:|---:|---:|---:|---|
| run_01, old queue | 438 | 11.135 ms | 2 | 0 | evidence incomplete |
| run_02, SimpleQueue | 440 | 3.345 ms | 0 | 0 | trace complete |
| run_03, SimpleQueue | 415 | 12.070 ms | 0 | 0 | trace complete |

All processes exited 0, observer had no errors, watchdog did not expire, and no nonzero command was emitted. Native capture did not trigger because direct publish stayed below 50 ms. Run_01 is unchanged and not relabeled. This confirms the queue fix improved completeness in two nominal runs; it does not prove it caused the 294 ms stall.

B1b remains BLOCKED. Historical timeout 304.510 ms/trace-bounded 318.592 ms remains UNRESOLVED. New run_08 measured direct actual publish 294.369 ms, CPU 0.467 ms, with expiration inside publish at 300.924 ms; no native stack was captured at that time. The cause in the function/thread blockage remains unidentified. QoS/executor/watchdog threshold were not changed; no motion occurred.

Raw evidence: `ai/evidence/trace_queue_delivery/`, `ai/evidence/trace_queue_zero_qualification/run_08/`, `ai/evidence/actual_disarmed_native/run_01..run_03/`, and code/scripts in `ai/evidence/isolated_publish_native/`. Branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. No commit/push/merge.


## Strict zero-only verification after nonblocking trace queue

Two independent strict preflights on the new code fingerprint PASSed: `run_strict_01` and `run_strict_02`. In each run owner GID/PID/start-time were stable, downstream source status was fresh (10.896 ms and 5.658 ms old at arm), epoch 0, explicit arm accepted, zero observation lasted 1.003 s / 1.005 s, stop acknowledgment was correlated, final commands were zero, shutdown trace completed with dropped=0. Watchdog receives were 119 / 170; maximum lease ages 103.441 / 131.074 ms (<300 ms), expiry=0. Native stack trigger did not occur because no publish exceeded 50 ms.

These are two new PASS runs; they do not complete the 10-run qualification or erase the run_08 FAIL. The producer queue fix has contention/fan-in tests; full regression 209 passed, two ROS builds, py_compile/diff-check exit 0. The motion gate remains BLOCKED until the actual publish stall is explained and the qualification is approved/completed. No PPO/SAC was run.

Raw evidence: `ai/evidence/actual_disarmed_native/run_strict_01/`, `run_strict_02/`, `strict_runs_summary.json`; queue source manifest and regressions: `ai/evidence/trace_queue_delivery/`.


## Third strict run with direct native observer

`run_strict_03` PASSed validation: explicit arm epoch 0, owner metadata stable for 101.596 ms, downstream status age 31.760 ms at arm, zero window 1.004 s, correlated stop acknowledgment, watchdog max age 130.089 ms, 116 receives, final zero, shutdown trace dropped=0. Direct publish did not reach the 50 ms trigger, so no native stack was captured. Same boot `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`; observer had no errors.

Three strict PASS runs after the queue fix are reliability samples; they do not explain run_08 FAIL and are insufficient for the 10-run qualification. `run_08` actual publish 294.369 ms / CPU 0.467 ms / expiry 300.924 ms remains the strongest signal. Cause in FastDDS/RMW/kernel is unidentified. B1b remains BLOCKED.

Raw evidence: `ai/evidence/actual_disarmed_native/run_strict_03/`; summary `strict_runs_summary.json`. Regression on current queue source: 209 passed, two package builds, py_compile and diff-check PASS at `ai/evidence/trace_queue_delivery/`.


## Independent audit of 10/10 strict zero-only runs after trace-queue fix

Raw artifacts from run_strict_01..10 were audited directly: each run had its own PID/GID, a single ROS owner matching the supervisor GID, fresh source status at arm, epoch 0, accepted arm, a zero-only window of at least one second, stop request/receipt/ack in order, zero final CSV and supervisor publishes, no watchdog expiry before stop, completed trace writer with dropped=0, and clean observer exit. All 10/10 PASS. Maximum lease age across the batch was <300 ms (per-run values in strict_10_run_audit.json). Batches ran sequentially; ROS_DOMAIN_ID 214 was reused but each Gazebo partition was distinct; no two runs overlapped. State this instead of calling the ROS domain independent.

This result meets zero-only pre-arm reliability on the current code and resolves the queue logging-completeness issue. It does not show that the actual publish stall was fixed: the earlier qualification's failed run_08 had direct publish 294.369 ms, thread CPU 0.467 ms, and watchdog expiry. The 10 new runs did not reproduce it, so the stack trigger did not fire. Historical/runtime stall cause remains UNRESOLVED. Candidate-to-final SAC suppression and runtime subscription exception still require review before policy motion. Overall B1b is incomplete; no policy movement was run.

Evidence: `ai/evidence/actual_disarmed_native/strict_10_run_audit.json` and `run_strict_01..10/`; regression: `ai/evidence/trace_queue_delivery/exit_codes.txt`.


## Gate 1 verification update

[Gate 1 decision report](policy_integration_resolution_2026-12-06.md) records two new disarmed sessions, including one 35-second window. These sessions verify the observer and zero-only commands. The cause of the lease expirations remains unresolved, so these sessions are not counted as post-fix qualification.


## Results after Fast DDS and teardown remediation

The supervisor loopback UDPv4 configuration and teardown changes achieved 10/10 strict zero-only preflights. The earlier attempt stopped at 1 PASS, 1 FAIL due to a SIGSEGV during Gazebo teardown. See [the fix and evidence](fastdds_loopback_remediation.md).
