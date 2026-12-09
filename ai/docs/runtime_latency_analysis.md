# Runtime Latency Before Pre-arm

**Current decision 2026-12-08:** The integration/startup blocker has been cleared based on 22 evidence-backed checks: 10/10 zero-only, bounded PPO/SAC motion and fault tests, and supervisor/bridge SIGSTOP and SIGKILL cases passed within their intended scope. [Current gate status and raw evidence](policy_integration_gate_status.md). Full goal navigation/Stage C is not complete; the states and failures below are historical and are not relabeled.


## Latest update — WSL clock and qualification correction, 2026-12-08

**The runtime pre-arm blocker has been cleared for the verified profile.** Windows QPC measurements found WSL MONOTONIC running 3.108% slow while Ubuntu timesyncd and Hyper-V implicit synchronization were both active. timesyncd was disabled, Hyper-V was retained, and clocksource/QoS/executor/safety limits were unchanged. The final 866.735s window had a rate error of +102.55ppm. The 10/10 zero-only runs PASS on the same source fingerprint; all 1237 final commands were zero, with a maximum lease age of 143.537ms; cooperative shutdown and trace completion passed, with no forced kill.

Bounded arc and PPO/SAC 0.8s tests showed real movement and passed stopping. Correlated SAC E-stop stops measured .026012/.053767s; SAC inference timeout stops measured .197447/.241749s; PPO LiDAR-loss stops measured .289301/.360209s (Gazebo/odometry), all below .85s, with no automatic re-arm. Current regression: 430 pytest, 2 ROS package builds, 67 Python files compiled, and diff-check PASS. Watchdog 300ms, heartbeat 250ms, and stop threshold .85s remain unchanged.

**The PASS scope covers startup/bounded integration and the faults that were tested; B1b/Stage C as a whole is not complete.** The goal has not been reached; longer runs/benchmarking were NOT RUN in this update. The latest supervisor/command-bridge SIGSTOP fallback tests from nonzero motion passed: .311467/.336671s and .276607/.337303s, before the primary E-stop; no automatic re-arm. SIGSTOP is not described as SIGKILL termination. Historical 304.510ms/318.592ms/rclpy causes remain UNRESOLVED and are not relabeled FAIL. Older BLOCKED/PASS decisions below are historical and tied to their run/fingerprint.

[Root-configuration analysis, complete results table, limitations, and raw evidence](wsl_clock_rate_remediation.md) · [Auditable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Current update — shutdown and sender timer gap, 2026-12-08

**B1b remained BLOCKED on runtime before arm; shutdown passed 10/10 zero-only runs.** An additional gap of 187.056ms was measured: a native wait of 165.651ms on the CPython GIL mutex, including 109.063ms blocked and 56.547ms runnable. Sampling of the actual GIL owner was validated; the owner of this particular long wait remains unknown. This is new evidence, not a correction or historical root cause. Stop was reused from the update thread for model validation, pidfd was used to wait for server exit, and a writer summary was required. All 1279 final commands in the batch were zero, maximum lease was 149.276ms, and there was no forced kill. Full regression: 430 PASS; two ROS package builds/py_compile/diff-check PASS; the initial regression setup failure is retained.

The next PPO attempt FAILed before arm: watchdog 311.737ms; there was a 314.861ms interval without a publish call, a timer gap of 323.198ms, and the next publish took only 0.417ms. All 376 observed final commands were zero and pose/targets did not change. SAC after that failure was NOT RUN. The no-arm diagnostic using native wait and `/proc` did not reproduce the delay; no runtime fix was established, and a healthy run is not used to erase the failure. Historical 304.510ms/318.592ms/rclpy causes remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures, and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical and tied to their run/fingerprint; they do not replace this update.


## Decision

BLOCKED on the runtime cause. One diagnostic cycle consisting of a minimal fixture, expanded tracing, and one strict zero-only run all passed. The strict run was armed based on fresh source status in epoch 0, then explicitly stopped. The 318,592 ms publish interval was not reproduced. No middleware or scheduling correction is supported by evidence. The historical 304,510 ms expiration and the cause of the 318,592 ms publish interval remain UNRESOLVED. The separate 10-run qualification was NOT RUN.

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

The largest strict supervisor publish used TID 1946, with 10,059 ms wall time and 4,765 ms CPU time. The largest bridge callback used TID 1805, with 24,349 ms wall time and 0,099 ms CPU time. The largest strict bridge entry gap was 197,363 ms, below the timeout. These are measurements from the current cycle and are not used to infer the old failure.

## Scheduler, GIL, resources, and overhead

The `perf` executable was unavailable. Root could list scheduler tracepoints, but kernel-wide scheduler tracing was not enabled in this test to limit overhead. This was a diagnostic choice for this run, not a conclusion that WSL lacks scheduler tracing. A sampler read `/proc` task stat, schedstat, wchan, context switches, PSI, and load every 100ms. `environment.log` contains a zero schedstat sample for the shell, while resource logs for the tasks have nonzero counters. Observed wchan values include threads sleeping in futex, socket, pipe, and epoll waits. These samples do not localize a native lock inside the publish call. There is no GIL-acquisition trace, futex ownership trace, or native stack from the failure time. CPU saturation, rendering contention, GIL contention, and DDS blocking remain hypotheses.

Strict CPU PSI avg10 ended at 2,52 percent; memory PSI avg10 was zero. Whole-process snapshots do not establish the source of a delay in any specific thread. The sampler performs file I/O outside the supervisor and bridge, but it can still compete for CPU/filesystem resources. There was no unsampled comparison run to quantify this cost.

The minimal run disabled Python timer/status tracing but retained publish, CPU-clock, bridge, and watchdog traces. Expanded tracing added timer/status events. These were two independent samples, with no controlled system load to attribute latency differences to the logger. Maximum supervisor elapsed time increased by 1,573ms while the median fell by 0,078ms. Maximum callback time increased by 8,081ms. There is no evidence that instrumentation caused a 300ms gap in these new runs. The separate cost measurement is in `trace_cost.txt`; it is not a substitute for measuring the whole pipeline.

## Readiness and acceptance

An offline test rejected source status aged 400ms; epoch, future/NaN/missing/duplicate source-time tests PASSed in the 155-test suite. The strict integration run required exactly one arm. Source status was at wall time 6807,183606; the arm trace was at 6807,207069968, about 23,464ms old. Epoch 0. Arm was accepted, followed by an explicit stop. Watchdog targets were zero, and the command trace and CSV were all zero. Validation used the raw status, source epoch boundary, and ownership snapshot.

Expiration before arm is fail-closed watchdog behavior after a command has been received and its lease then loses freshness. Under the current preflight contract, this still counts as an operational FAIL. Acceptance was not changed because fail-closed behavior worked. The new cycle had one strict PASS and did not meet 10/10.

## Regression and evidence

155 pytest PASS, two ROS package builds PASS, py_compile and git diff --check exit 0. Commands are in `ai/evidence/runtime_latency/regression.sh`. The bridge CPU overlay build exited 0; see `bridge_build.log` and `bridge_cpu.hpp`. Each run's raw evidence includes `supervisor.jsonl`, `bridge-PID.bin`, `watchdog.jsonl`, `resources.jsonl`, endpoint snapshots, any explicit arm, clock and stop logs. `run.sh`, `analyze.py`, `validate.py`, and summary JSON files reproduce the calculations. All runs exited 0. The older four-uint64 binary frame requires the older parser.

The working tree was not committed; all historical evidence was preserved. Branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. Exact Git status/diff summary is in `ai/evidence/runtime_latency/git-status.txt` and `git-diff-stat.txt`.

## Final scheduling diagnosis

See `focused_scheduling_diagnosis.md` and `ai/evidence/scheduling_diagnosis`. One strict zero-only run FAILed at the owner snapshot because the node name was unknown, before arm. Testing stopped with no retry. The watchdog expired after abort/cleanup, about 301,222ms after the final publish-return; wheel targets remained zero. No long publication latency was observed in this run. The scheduler trace filter's local PID did not match the kernel TID in WSL; the namespace probe confirmed local PID 519 versus kernel PID 14527. Therefore, the trace cannot distinguish scheduler wait, middleware blocking, or GIL contention. The previous root cause remains UNRESOLVED. Reset/re-arm was NOT RUN after the gate failure. Current tests: 155 pytest, two ROS builds, py_compile and diff-check PASS. Gate 1 is BLOCKED.


## Update: trace-writer mutex — 2026-12-06

A logger instrumentation defect was demonstrated with fault injection: `Queue.put_nowait` still acquires the mutex in a blocking manner. When another thread held the mutex, `trace_event` did not return for 500ms. The pre-fix test FAILed; two other tests PASSed. This verifies a logger defect, not the cause of the historical 304.510ms watchdog timeout.

Minimal fix: the producer acquires the mutex with `blocking=False`; if it is busy or the queue is full, the dropped count increases and the record is discarded. The producer does not wait or write files. An incomplete trace still fails evidence-completeness acceptance. The GIL and OS scheduling can still delay a thread; this fix does not guarantee real-time behavior.

The old `cmd_vel_publish_call` timestamp was recorded before enqueue; the interval to `publish_return` included the initial enqueue and part of the final trace event. Therefore, the earlier 318.592ms/305.030ms values were bounded by trace markers and cannot be claimed as entirely inside the native ROS publish. New source records `publish_started_ns`/`publish_finished_ns` and CPU time immediately around the actual publish, after the first trace event and before the last. Old evidence remains unchanged.

Current verification: 208 pytest PASS; `robot_aplus_description` and `robot_aplus_simulation` builds PASS; py_compile and `git diff --check` PASS, all exit codes 0. Three new tests cover mutex contention, a full queue, and normal event preservation. Runtime `zero_run_01` PASS: 485 zero call/return pairs, 116 receive/refresh pairs, max lease age 133.296ms, no expiration, explicit arm at epoch 0, validated owner, correlated stop `preflight-43425`, completed trace with dropped=0. Maximum actual publish was 2.029874ms; maximum call-trace overhead was 0.283729ms; maximum return-trace overhead was 0.256874ms. All 66 observed final Twist rows were zero; downstream reported `wheel_targets_zero=true` after stop. No motion was run.

The observer had one `/proc` read error at the lifecycle tail; the raw record was kept, but `/proc` samples are not treated as complete through teardown. The native-stack trigger did not fire. Differences between runs do not prove lower latency from the logger fix because the stall did not recur in the control baseline.

Historical latency cause: UNRESOLVED. Overall B1b: BLOCKED; policy-motion acceptance has not been met. The new 10-run qualification after the logger fix was not run. Runs `run_02`/`run_03` before the fix and `zero_run_01` after it are independent measurements, not one qualification. Next: verify the candidate path in a zero-only fixture and capture direct-publish/native-stack evidence if the stall recurs; do not infer lock ownership from futex data or low CPU time alone.

Evidence: `ai/evidence/trace_queue_contention/` contains `before_fix.log`, `after_fix.log`, `regression.sh`, `pytest.log`, `colcon.log`, `exit_codes.txt`, `zero_run_01/`, `analysis_zero_run_01.json`, `direct_publish_timing.csv`, `direct_publish_summary.json`, `source_manifest.json`, `git-status.txt`, `git-diff-stat.txt`, and `tracked-changes.patch`. The watchdog threshold of 300ms and stop threshold of 0.85s remain unchanged. No commit/push/merge or changes to main/Overleaf/checkpoints.


## Qualification after the logger fix: stopped at run_08

The separate `trace_queue_zero_qualification` attempt used manifest `4e37bdc8cb1b081dd493c8f711161e3c7276823404bc8bcd40099b393a44a5f9`: `run_01`–`run_07` PASS; `run_08` FAILed before arm; `run_09`–`run_10` NOT RUN. The batch stopped at the first failure, with no retry. Raw outcomes and limits were retained.

New evidence is stronger than the old trace: actual publish sequence 67 started at 82667346028887 ns and ended at 82667640398355 ns, elapsed 294.369468ms; thread CPU was 0.466975ms. The watchdog expired at 82667600855484 ns, command age 300.924ms, during the actual publish call. Trace dropped=0/completed=true. The supervisor rejected arm because downstream=expired; every publish was zero. There was no native stack or `/proc` sampler by TID in this batch, so the lock and the distinction between blocking and scheduling at this event remain unknown.

The queue fix did not eliminate publish delay: fault injection confirmed a logger defect, but it is not considered the explanation for the historical timeout. This is a new reproduction of an actual publish stall with timestamps independent of the logger. Do not assign its root cause retroactively to the historical run. B1b is BLOCKED. The next diagnostic step requires capturing a native stack inside publish in an isolated ROS zero-only fixture before reopening Gazebo qualification. No motion was run.

Evidence: `ai/evidence/trace_queue_zero_qualification/outcomes.json`, `runs.csv`, `failure_timeline.json`, `run_08/`, and `frozen_manifest.json`. Regression on the source remains 208 pytest PASS / two package builds PASS; source and tracked diff remained frozen during the batch.


## Actual supervisor and full session without arming

`actual_supervisor_01` (synthetic fixture, no simulator/controller): 3565 zero publishes; maximum interval 9.962123ms, thread CPU 9.307399ms; no native capture trigger, both processes exited 0. This is not acceptance for the full configuration.

`actual_disarmed_native/run_01` used the actual supervisor with ROS/Gazebo bridge/world, without calling arm: 438 zero `publish_return` events, maximum direct interval 11.134566ms, no watchdog expiration, observer/child exited 0. The diagnostic wrapper records call state in mmap and rejects every nonzero command. Native capture did not trigger because no call was pending for >50ms. The issue was not reproduced.

However, the supervisor summary recorded dropped=2, completed=true. TRACE COMPLETENESS FAIL; this run does not count as a strict PASS or qualification. The queue fix can drop events when the mutex is busy and may reduce completeness; the 2 dropped events were not classified separately as full-queue or mutex-busy, so the exact cause must not be guessed from the total. The producer queue must be fixed/verified so it avoids waiting on the writer mutex while retaining records under nominal load; do not relax the dropped=0 criterion. Do not run more Gazebo after this finding.

Evidence: `ai/evidence/actual_disarmed_native/run_01/diagnostic_result.json`, `supervisor.jsonl.summary.json`, `proc_observer_summary.json`, bridge binary, watchdog traces, and `diagnostic/sitecustomize.py`. Historical files were preserved. The native stack for a real stall remains UNOBSERVED; B1b is BLOCKED. Production source was not changed in that update; only scripts/evidence were added. A fixture pass is not evidence that the root cause was resolved.


## Queue delivery correction and disarmed verification — 2026-12-06

Queue tracing was changed from mutex-based `queue.Queue` to a bounded adapter on CPython `SimpleQueue`: capacity tokens limit it to 8192 records, a separate slot is reserved for the shutdown sentinel, and the writer returns capacity when it receives a record. The producer uses `SimpleQueue.get_nowait/put`; it does not call `Queue.mutex` or the private `_put` API. When capacity is genuinely exhausted, drops are counted and acceptance still fails. Shutdown does not delete pending records. Concurrent-producer and active-writer tests check FIFO per producer, no record loss, counted overflow, and preservation of records on close.

Current source verification: 209 pytest PASS; two ROS package builds PASS; py_compile and `git diff --check` PASS. Complete exit codes are in `ai/evidence/trace_queue_delivery/exit_codes.txt`.

Actual full-stack disarmed runs:

| Run | Publish zero | max actual publish | Dropped | arm | Result |
|---|---:|---:|---:|---:|---|
| run_01, old queue | 438 | 11.135 ms | 2 | 0 | evidence incomplete |
| run_02, SimpleQueue | 440 | 3.345 ms | 0 | 0 | trace complete |
| run_03, SimpleQueue | 415 | 12.070 ms | 0 | 0 | trace complete |

All processes exited 0, the observer had no errors, the watchdog did not expire, and no nonzero command was sent. Native capture did not trigger because direct publish remained below 50ms. `run_01` is unchanged and not relabeled. This confirms the queue fix restored completeness in two nominal runs, but does not prove it caused the 294ms stall.

B1b remains BLOCKED. The historical 304.510ms timeout/318.592ms trace-bounded interval remains UNRESOLVED. New `run_08` measured a direct actual publish of 294.369ms, CPU 0.467ms, with expiration inside the publish; no native stack was captured at that time. The causal function/thread blockage has not been identified. QoS/executor/watchdog thresholds were not changed; no motion.

Raw evidence: `ai/evidence/trace_queue_delivery/`, `ai/evidence/trace_queue_zero_qualification/run_08/`, `ai/evidence/actual_disarmed_native/run_01..run_03/`, and code/scripts in `ai/evidence/isolated_publish_native/`. Branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. No commit/push/merge.


## Strict zero-only verification after nonblocking trace queue

Two independent strict preflights on the new source fingerprint PASSed: `run_strict_01` and `run_strict_02`. Each had stable owner GID/PID/start-time, fresh downstream source status at arm (10.896ms and 5.658ms), epoch 0, accepted explicit arm, zero observation windows of 1.003s / 1.005s, correlated stop acknowledgment, final commands zero, shutdown trace complete, and dropped=0. Watchdog receives were 119 / 170; maximum lease ages were 103.441 / 131.074ms (<300ms), expiry=0. Native-stack capture did not trigger because no publish exceeded 50ms.

These are two new PASS runs; they do not complete the 10-run qualification or erase `run_08` FAIL. The queue producer fix has contention/fan-in tests; full regression 209 passed, two ROS builds, py_compile/diff-check exit 0. The motion gate remains BLOCKED until the actual publish stall is explained and qualification is approved/completed. PPO/SAC were not run.

Raw evidence: `ai/evidence/actual_disarmed_native/run_strict_01/`, `run_strict_02/`, `strict_runs_summary.json`; queue source manifest and regressions: `ai/evidence/trace_queue_delivery/`.


## Third strict run with direct native observer

`run_strict_03` passed its validator: explicit arm at epoch 0, owner metadata stable for 101.596ms, downstream status age 31.760ms at arm, zero window 1.004s, correlated stop acknowledgment, watchdog max age 130.089ms, 116 receives, final commands zero, shutdown trace dropped=0. Direct publish did not reach the 50ms trigger, so no native stack was captured. Same boot ID `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`; observer had no errors.

Three strict PASS runs after the queue fix are reliability samples; they do not explain `run_08` FAIL and are not enough for the 10-run qualification. `run_08` remains the strongest indication: actual publish 294.369ms / CPU 0.467ms / expiration 300.924ms. The cause in FastDDS/RMW/kernel is unknown. B1b remains BLOCKED.

Raw evidence: `ai/evidence/actual_disarmed_native/run_strict_03/`; summary `strict_runs_summary.json`. Regression on the current queue source: 209 passed, 2 package builds, py_compile and diff-check PASS at `ai/evidence/trace_queue_delivery/`.


## Independent audit of 10/10 strict zero-only runs after the trace-queue fix

A direct audit of the raw artifacts for `run_strict_01`–`run_strict_10` found each run had a separate PID/GID, a sole ROS owner matching the supervisor GID, fresh source status at arm, epoch 0, accepted arm, a zero window of at least one second, stop request/receipt/ack in order, all-zero final CSV and supervisor publishes, no watchdog expiration before stop, a completed trace writer with dropped=0, and clean observer exit. All 10/10 PASSed. Maximum lease age across the batch was <300ms (per-run values are in `strict_10_run_audit.json`). Runs were sequential; ROS_DOMAIN_ID 214 was reused, but each Gazebo partition was unique and no runs overlapped. This reuse is stated explicitly; the domains are not described as independent.

These results qualify zero-only pre-arm reliability on the current code and fix the trace-queue logging-completeness issue. They do not prove the actual publish stall was fixed: the earlier qualification `run_08` FAIL had a direct publish of 294.369ms, thread CPU of 0.467ms, and watchdog expiration. The ten new runs did not reproduce it, so no stack trigger was obtained. The historical/runtime stall root cause remains UNRESOLVED. Candidate-to-final SAC suppression and the runtime subscription exception also still require review before policy motion. Overall B1b is not complete; no policy movement was run.

Evidence: `ai/evidence/actual_disarmed_native/strict_10_run_audit.json` and `run_strict_01..10/`; regression: `ai/evidence/trace_queue_delivery/exit_codes.txt`.


## Gate 1 verification update

A disarmed diagnostic session and stack-capture validation are added in the [Gate 1 report](policy_integration_resolution_2026-12-06.md). Run 06 showed a futex wait inside publish and watchdog lease expiry during the same interval. The native root cause remains unknown. Two new tests did not trigger stack capture.
