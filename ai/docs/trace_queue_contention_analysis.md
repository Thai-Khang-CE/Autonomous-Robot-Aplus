# Trace queue contention and publish measurement limits


## Update: trace writer mutex — 2026-12-06

An instrumentation defect was demonstrated through fault injection: Queue.put_nowait still acquires the mutex in a blocking manner. When another thread holds the mutex, trace_event does not return within 500 ms. The pre-fix test FAIL, two other tests PASS. This verifies a logger defect; it is not yet evidence of the cause of the historical watchdog 304.510 ms.

Minimal fix: the producer acquires the mutex with blocking=False; if busy or the queue is full, it increments dropped and discards the record. It does not wait for the writer or write files in the producer. An incomplete trace still fails evidence completeness. The GIL and OS scheduling can still delay the thread; the fix provides no real-time guarantee.

The old cmd_vel_publish_call timestamp was taken before enqueue; the interval to publish_return includes the initial enqueue and the beginning of the final trace. Thus the previous 318.592 ms/305.030 ms intervals are trace-enclosed intervals; they cannot be asserted to occur entirely in native ROS publish. The new source records publish_started_ns/publish_finished_ns and CPU-time immediately around actual publish, after the initial trace and before the final trace. Old evidence is preserved.

Current verification: 208 pytest PASS; robot_aplus_description and robot_aplus_simulation build PASS; py_compile and git diff --check PASS, all exit codes 0. Three new tests cover mutex contention, full queue and normal event preservation. Runtime zero_run_01 PASS: 485 zero call/return, 116 receive/refresh, max lease age 133.296 ms, no expiration, explicit arm epoch0, validated owner, correlated stop preflight-43425, completed trace dropped=0. Actual publish max 2.029874 ms; call-trace overhead max 0.283729 ms; return-trace overhead max 0.256874 ms. All 66 observed final Twist rows are zero; downstream reports wheel_targets_zero=true after stop. No motion was run.

The observer has one proc read error at the lifecycle tail; raw evidence is preserved, and proc samples are not considered complete throughout teardown. The native stack trigger did not occur. Differences between runs are insufficient to demonstrate reduced latency from the logger fix because the stall was not reproduced in the control baseline.

Historical latency cause: UNRESOLVED. B1b overall: BLOCKED, policy-motion acceptance has not been achieved. A new 10-run qualification after the logger fix has not been run. The pre-fix run_02/03 and post-fix zero_run_01 are independent measurements, not combined into a qualification. Next step: verify the candidate path on a zero-only fixture and capture direct-publish/native-stack when the stall recurs; do not infer the lock owner from futex or low CPU alone.

Evidence: ai/evidence/trace_queue_contention/ contains before_fix.log, after_fix.log, regression.sh, pytest.log, colcon.log, exit_codes.txt, zero_run_01/, analysis_zero_run_01.json, direct_publish_timing.csv, direct_publish_summary.json, source_manifest.json, git-status.txt, git-diff-stat.txt and tracked-changes.patch. The watchdog 300 ms and stop 0.85 s thresholds are unchanged. No commit/push/merge or main/Overleaf/checkpoints changes.


## Qualification after the logger fix: stopped at run_08

Separate attempt trace_queue_zero_qualification, manifest 4e37bdc8cb1b081dd493c8f711161e3c7276823404bc8bcd40099b393a44a5f9: run_01–07 PASS; run_08 FAIL before arm; run_09–10 NOT RUN. The batch stopped at the first failure, without retry. Raw outcomes and all limits are preserved.

New evidence is stronger than the old trace: actual publish sequence 67 started at 82667346028887 ns, finished at 82667640398355 ns, elapsed 294.369468 ms; thread CPU 0.466975 ms. The watchdog expired at 82667600855484 ns, command age 300.924 ms, inside the actual publish call. Trace dropped=0/completed=true. The supervisor rejected arm because downstream=expired; all publishes were zero. This batch has no native stack or proc sampler by TID; the lock has not been identified, nor blocking distinguished from scheduling in this specific occurrence.

The queue fix did not eliminate publish delay: the logger defect was confirmed by fault injection but is not considered an explanation of the historical timeout. This is a new reproduction of actual publish stall, with timestamps separated from the logger. No root cause is retrospectively assigned to the historical run. B1b BLOCKED. The next diagnosis step requires capturing the native publish stack in an isolated zero-only ROS fixture before reopening Gazebo qualification. No motion was run.

Evidence: ai/evidence/trace_queue_zero_qualification/outcomes.json, runs.csv, failure_timeline.json, run_08/ and frozen_manifest.json. Source regression remains 208 pytest PASS / two package builds PASS; source and tracked diff were frozen and unchanged throughout the batch.


## Queue delivery correction and disarmed verification — 2026-12-06

The trace queue was changed from mutex-based `queue.Queue` to a bounded adapter on CPython `SimpleQueue`: capacity tokens limit it to 8192 records, the shutdown sentinel has a separate slot, and the writer returns capacity when receiving a record. The producer uses `SimpleQueue.get_nowait/put`; it does not call `Queue.mutex` or the private `_put` API. When capacity is actually exhausted, drops are counted and acceptance still fails. Shutdown does not delete pending records. Tests with concurrent producers and a writer processing records check per-producer FIFO, no lost records, counted overflow and record preservation on close.

Current source verification: 209 pytest PASS; two ROS package builds PASS; py_compile and `git diff --check` PASS. Full exit codes are in `ai/evidence/trace_queue_delivery/exit_codes.txt`.

Actual full-stack disarmed runs:

| Run | Publish zero | max actual publish | Dropped | arm | Result |
|---|---:|---:|---:|---:|---|
| run_01, old queue | 438 | 11.135 ms | 2 | 0 | evidence incomplete |
| run_02, SimpleQueue | 440 | 3.345 ms | 0 | 0 | trace complete |
| run_03, SimpleQueue | 415 | 12.070 ms | 0 | 0 | trace complete |

All processes exit0, no observer errors, no watchdog expiry, no nonzero output. Native capture did not trigger because direct publish was below 50 ms. Run_01 is preserved; no relabeling. This confirms that the queue fix restores completeness in two nominal runs; it does not yet prove that the queue caused the 294 ms stall.

B1b remains BLOCKED. Historical timeout 304.510 ms/trace-enclosed 318.592 ms remains UNRESOLVED. The new Run_08 measured direct actual publish 294.369 ms, CPU 0.467 ms, with expiry inside publish; there is no native stack at that moment. The causal function/thread blockage remains unidentified. No QoS/executor/watchdog threshold changes, no motion.

Raw evidence: `ai/evidence/trace_queue_delivery/`, `ai/evidence/trace_queue_zero_qualification/run_08/`, `ai/evidence/actual_disarmed_native/run_01..run_03/`, with code/scripts in `ai/evidence/isolated_publish_native/`. Branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. No commit/push/merge.


## Strict zero-only verification after nonblocking trace queue

Two independent strict preflights on the new code fingerprint PASS: `run_strict_01` and `run_strict_02`. Each has stable owner GID/PID/start-time, fresh downstream source status (10.896 ms and 5.658 ms at arm), epoch0, explicit arm accepted, zero observation 1.003 s / 1.005 s, correlated stop ack, final commands zero, shutdown trace completed and dropped=0. Watchdog receives respectively 119 / 170; max lease age 103.441 / 131.074 ms (<300 ms), expiry=0. The native stack trigger did not occur because there was no publish >50 ms.

These are two new PASS results; they do not complete the 10-run qualification or erase run_08 FAIL. The fixed producer queue has contention/fan-in tests, full regression 209 passed, two ROS builds, py_compile/diff-check exit0. The motion gate remains BLOCKED until the actual publish stall is explained and qualification is approved/completed. PPO/SAC were not run.

Raw: `ai/evidence/actual_disarmed_native/run_strict_01/`, `run_strict_02/`, `strict_runs_summary.json`; queue source manifest and regressions: `ai/evidence/trace_queue_delivery/`.


## Third strict run with direct native observer

`run_strict_03` PASS validator: explicit arm epoch0, stable owner metadata 101.596 ms, downstream status age 31.760 ms at arm, zero window 1.004 s, stop ack correlated, watchdog max age 130.089 ms, 116 receives, final zero, shutdown trace dropped0. Direct publish did not reach trigger 50 ms, so there is no native stack. Same boot `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`; no observer errors.

Three strict PASS results after the queue fix are reliability samples; they do not explain run_08 FAIL and are insufficient for a 10-run qualification. `run_08` actual publish 294.369 ms / CPU 0.467 ms / expiry 300.924 ms remains the strongest indication. The cause in FastDDS/RMW/kernel remains unidentified. B1b remains BLOCKED.

Raw: `ai/evidence/actual_disarmed_native/run_strict_03/`; summary `strict_runs_summary.json`. Current queue source code regression: 209 passed, 2 packages build, py_compile and diff check PASS in `ai/evidence/trace_queue_delivery/`.


## Independent audit of 10/10 strict zero-only runs after the trace queue fix

Raw artifacts run_strict_01..10 were directly audited: each run has separate PID/GID, a unique ROS owner matching the supervisor GID, fresh source status at arm, epoch0, arm accepted, a full one-second zero window, ordered stop request/receipt/ack, final CSV and every supervisor publish zero, no watchdog expiry before stop, trace writer completed and dropped0, clean observer exit. All 10/10 PASS. Max lease age across the batch <300 ms (per-run values in strict_10_run_audit.json). Batches ran sequentially, reusing ROS_DOMAIN_ID 214 but with a separate Gazebo partition for each; no two runs were concurrent. This is explicitly stated instead of calling the domains independent.

This result achieves zero-only pre-arm reliability on the current code and resolves the queue's missing-log issue. It does not prove the actual publish stall is fixed: the previous qualification's FAIL run_08 had direct publish 294.369 ms, thread CPU 0.467 ms and watchdog expiry. The ten new runs did not reproduce it to trigger stack capture. Therefore the historical/runtime stall root cause remains UNRESOLVED. Candidate-to-final SAC suppression and the runtime subscription exception also still require review before policy motion. B1b overall is not complete; no policy movement was run.

Evidence: `ai/evidence/actual_disarmed_native/strict_10_run_audit.json` and `run_strict_01..10/`; regression: `ai/evidence/trace_queue_delivery/exit_codes.txt`.
