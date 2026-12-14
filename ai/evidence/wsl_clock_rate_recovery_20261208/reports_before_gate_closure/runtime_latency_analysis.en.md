<!-- English translation; original record unchanged. Source: ai/evidence/wsl_clock_rate_recovery_20261208/reports_before_gate_closure/runtime_latency_analysis.md; SHA256: 0c71eab070d208dec4457cd7acfa5f008a9f08cf5126d74f094d8117bd394f0b -->

# Runtime latency before pre-arm

## Latest update - WSL clock and qualification remediation, 2026-12-08

**The runtime pre-arm blocker was cleared on the validated profile.** Windows QPC measurements found WSL MONOTONIC running 3.108% slow while Ubuntu timesyncd and Hyper-V implicit synchronization were both active. timesyncd was disabled and Hyper-V retained; clocksource, QoS, executor, and safety limits were unchanged. The final 866.735 s window had a rate error of +102.55 ppm. 10/10 zero-only runs passed on the same source fingerprint, with 1,237 final commands all zero, a maximum lease age of 143.537 ms, and cooperative shutdown/complete traces with no forced kill.

Bounded arcs and the 0.8 s PPO/SAC checks produced real motion and passed their stop checks. The new correlated SAC E-stop stopped in 0.026012/0.053767 s; SAC inference timeout in 0.197447/0.241749 s; and PPO LiDAR loss in 0.289301/0.360209 s (Gazebo/odometry), all below 0.85 s, with no automatic re-arm. Current verification passed 430 pytest tests, 2 ROS package builds, 67 Python compilation checks, and diff-check. The watchdog remains at 300 ms, heartbeat at 250 ms, and stop limit at 0.85 s.

**The PASS scope is startup/bounded integration and the faults actually tested; B1b/Stage C as a whole is not complete.** The goal was not reached; longer runs/benchmarking were NOT RUN in this cycle. New supervisor/command-bridge SIGSTOP-from-nonzero checks passed: 0.311467/0.336671 s and 0.276607/0.337303 s, before the primary E-stop; there was no automatic re-arm. SIGSTOP is not described as SIGKILL termination. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED; their existing FAIL records have not been relabeled. Earlier BLOCKED/PASS decisions below are historical and tied to their run/fingerprint.

[Root configuration analysis, complete results table, limitations, and raw evidence](wsl_clock_rate_remediation.md) · [Auditable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).

## Current update - shutdown and sender timer gap, 2026-12-08

**B1b remained BLOCKED on runtime before arm; shutdown passed 10/10 zero-only runs.** An additional gap of 187.056ms was measured: a native wait of 165.651ms on the CPython GIL mutex, including 109.063ms blocked and 56.547ms runnable. Sampling of the actual GIL owner was validated; the owner of this particular long wait remains unknown. This is new evidence, not a correction or historical root cause. Stop was reused from the update thread for model validation, pidfd was used to wait for server exit, and a writer summary was required. All 1279 final commands in the batch were zero, maximum lease was 149.276ms, and there was no forced kill. Full regression: 430 PASS; two ROS package builds/py_compile/diff-check PASS; the initial regression setup failure is retained.

The next PPO run FAILED before arming: watchdog age was 311.737 ms; there was a 314.861 ms interval with no publish call, a 323.198 ms timer gap, and the next publish took only 0.417 ms. All 376 observed final commands were 0 and pose/targets did not change. SAC after the failure was NOT RUN. The no-arm diagnostic with native wait and /proc did not reproduce the delay; no runtime fix was proven. A healthy run is not used to erase the failure. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures, and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical and do not replace this update.

## Decision

BLOCKED on the runtime cause. One diagnostic cycle consisting of a minimal fixture, expanded tracing, and one strict zero-only run all passed. The strict run was armed based on fresh source status in epoch 0, then explicitly stopped. The 318.592ms publish interval was not reproduced. No middleware or scheduling correction is supported by evidence. The historical 304.510ms expiration and the cause of the 318.592ms publish interval remain UNRESOLVED. The separate 10-run qualification was NOT RUN.

## Correction to the earlier timeline

In `startup_readiness/strict_1`, supervisor sequence 5 began its publish at 1513859777403 ns and returned at 1514178369309 ns, an elapsed 318,591906 ms. The watchdog expired at 1514116673479 ns, within that interval. The preceding bridge callback at 1513812153938–1513812822650 ns lasted 0,668712 ms. The next callback at 1514177808455–1514177919794 ns lasted 0,111339 ms and ended before the supervisor publish-return. The 365,654517 ms interval was between the two callback entries. The longest callback in the entire run was 14,201343 ms. Therefore, “callback took 365,655 ms” should be understood as the interval between callback entries.

The overlapping timestamps confirm that the publish interruption and bridge-receive gap bracketed the expiration. Twist has no end-to-end ID. There is not enough evidence to assign sequence 5 to a specific callback. The old supervisor TID was not logged; the bridge callback near this interval used thread 721 in process 721.

The supervisor calls `rclpy.spin` with the default SingleThreadedExecutor, a 50ms steady timer, and subscriptions in the default mutually exclusive callback group. Python `publisher.publish` obtains the handle and then calls native `__publisher.publish`. Handle/context work, Python-to-message conversion, RMW, and scheduling can all contribute to the elapsed time inside the call. The bridge `parameter_bridge` uses `rclcpp::spin`, a single-threaded executor, and the default callback group. The snapshot also includes the Gazebo clock callback thread, the supervisor subprocess topology, and a writer thread. This configuration was not changed during the cycle.

## Current diagnosis

The Python logger now records `tid` and `thread_cpu_ns`. The bridge diagnostic uses a five-`uint64` binary record containing sequence, monotonic_ns, tid, code, and cpu_ns. CPU fields use `CLOCK_THREAD_CPUTIME_ID`; wall time uses `CLOCK_MONOTONIC`. Python uses `thread_time_ns` and `monotonic_ns`. CPU clocks from different threads are not subtracted. Boot IDs match within each run. The bridge local sequence is continuous, all six conversion/publish markers completed, and the ROS shutdown trace is present.

The two clock reads are not atomic. Some short samples show CPU duration greater than wall duration because of read order and WSL timing precision. Those samples are not used to quantify scheduler delay by subtracting CPU from wall time. A long wall interval with little thread CPU only shows that the elapsed time is not explained by that thread's CPU execution; it can still include blocking and descheduling.

| Run | Supervisor publish median/max wall ms | Bridge callback median/max wall ms | Max lease age ms | Result |
|---|---|---|---:|---|
| minimal | 0,431 / 6,851 | 0,113 / 9,639 | 129,959 | PASS, fixture did not arm |
| expanded | 0,352 / 8,423 | 0,119 / 17,720 | 139,108 | PASS, fixture did not arm |
| strict | 0,331 / 10,059 | 0,110 / 24,349 | 206,277 | PASS, explicit zero-only arm |

The largest strict supervisor publish used TID 1946, with 10.059ms wall time and 4.765ms CPU time. The largest bridge callback used TID 1805, with 24.349ms wall time and 0.099ms CPU time. The largest strict bridge entry gap was 197.363ms, below the timeout. These are measurements from the current cycle and are not used to infer the old failure.

## Scheduler, GIL, resources, and overhead

The `perf` executable was unavailable. Root could list scheduler tracepoints, but kernel-wide scheduler tracing was not enabled in this test to limit overhead. This was a diagnostic choice for this run, not a conclusion that WSL lacks scheduler tracing. A sampler read `/proc` task stat, schedstat, wchan, context switches, PSI, and load every 100ms. `environment.log` contains a zero schedstat sample for the shell, while resource logs for the tasks have nonzero counters. Observed wchan values include threads sleeping in futex, socket, pipe, and epoll waits. These samples do not localize a native lock inside the publish call. There is no GIL-acquisition trace, futex ownership trace, or native stack from the failure time. CPU saturation, rendering contention, GIL contention, and DDS blocking remain hypotheses.

Strict CPU PSI avg10 ended at 2,52 percent; memory PSI avg10 was zero. Whole-process snapshots do not establish the source of a delay in any specific thread. The sampler performs file I/O outside the supervisor and bridge, but it can still compete for CPU/filesystem resources. There was no unsampled comparison run to quantify this cost.

The minimal run disabled Python timer/status tracing but retained publish, CPU-clock, bridge, and watchdog traces. Expanded tracing added timer/status events. These were two independent samples, with no controlled system load to attribute latency differences to the logger. Maximum supervisor elapsed time increased by 1,573ms while the median fell by 0,078ms. Maximum callback time increased by 8,081ms. There is no evidence that instrumentation caused a 300ms gap in these new runs. The separate cost measurement is in `trace_cost.txt`; it is not a substitute for measuring the whole pipeline.

## Readiness and acceptance

An offline test rejected source status aged 400ms; epoch, future/NaN/missing/duplicate source-time tests PASSed in the 155-test suite. The strict integration run required exactly one arm. Source status was at wall time 6807,183606; the arm trace was at 6807,207069968, about 23,464ms old. Epoch 0. Arm was accepted, followed by an explicit stop. Watchdog targets were zero, and the command trace and CSV were all zero. Validation used the raw status, source epoch boundary, and ownership snapshot.

Expiration before arm is fail-closed watchdog behavior after a command has been received and its lease then loses freshness. Under the current preflight contract, this still counts as an operational FAIL. Acceptance was not changed because fail-closed behavior worked. The new cycle had one strict PASS and did not meet 10/10.

## Regression and evidence

155 pytest PASS, two ROS package builds PASS, py_compile and git diff --check exit 0. Commands are in `ai/evidence/runtime_latency/regression.sh`. The bridge CPU overlay build exited 0; see `bridge_build.log` and `bridge_cpu.hpp`. Each run's raw evidence includes `supervisor.jsonl`, `bridge-PID.bin`, `watchdog.jsonl`, `resources.jsonl`, endpoint snapshots, any explicit arm, clock and stop logs. `run.sh`, `analyze.py`, `validate.py`, and summary JSON files reproduce the calculations. All runs exited 0. The older four-uint64 binary frame requires the older parser.

The working tree remains uncommitted and all historical evidence is preserved. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Exact Git status/diff summaries are in ai/evidence/runtime_latency/git-status.txt and git-diff-stat.txt.

## Final scheduling diagnosis

See focused_scheduling_diagnosis.md and ai/evidence/scheduling_diagnosis. One strict zero-only run FAILed at the owner snapshot because the node name was unknown, before arm. Testing stopped; no retry was made. The watchdog expired after abort/cleanup, about 301,222 ms after the last publish return, while wheel targets remained zero. No large publish latency was observed in this run. The scheduler trace's local PID filter did not match the kernel TID in WSL; the namespace probe confirmed local PID 519 versus kernel PID 14527. Therefore the trace could not distinguish scheduler wait, middleware blocking, or GIL contention. The old root cause remains UNRESOLVED. Reset/re-arm was NOT RUN after the gate failure. Current results: 155 pytest, two ROS builds, py_compile, and diff-check PASS. Gate 1 is BLOCKED.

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

## Actual supervisor and full disarmed session

`actual_supervisor_01` (synthetic fixture, no simulator/controller): 3565 zero publishes; maximum interval 9.962123ms, thread CPU 9.307399ms; no native capture trigger, both processes exited 0. This is not acceptance for the full configuration.

`actual_disarmed_native/run_01` used the actual supervisor with ROS/Gazebo bridge/world, without calling arm: 438 zero `publish_return` events, maximum direct interval 11.134566ms, no watchdog expiration, observer/child exited 0. The diagnostic wrapper records call state in mmap and rejects every nonzero command. Native capture did not trigger because no call was pending for >50ms. The issue was not reproduced.

However, the supervisor summary recorded dropped=2, completed=true. TRACE COMPLETENESS FAIL; this run does not count as a strict PASS or qualification. The queue fix can drop events when the mutex is busy and may reduce completeness; the two dropped events were not classified separately as full-queue or mutex-busy, so the exact cause must not be guessed from the total. The producer queue must be fixed/verified so it avoids waiting on the writer mutex while retaining records under nominal load; do not relax the dropped=0 criterion. Do not run more Gazebo after this finding.

Evidence: `ai/evidence/actual_disarmed_native/run_01/diagnostic_result.json`, `supervisor.jsonl.summary.json`, `proc_observer_summary.json`, bridge binary, watchdog traces, and `diagnostic/sitecustomize.py`. Historical files were preserved. The native stack for a real stall remains UNOBSERVED; B1b is BLOCKED. Production source was not changed in that update; only scripts/evidence were added. A fixture pass is not evidence that the root cause was resolved.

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

A disarmed diagnostic session and stack-capture validation are added in the [Gate 1 report](b1b_gate_resolution_2026-12-06.md). Run 06 showed a futex wait inside publish and watchdog lease expiry during the same interval. The native root cause remains unknown. Two new tests did not trigger stack capture.
