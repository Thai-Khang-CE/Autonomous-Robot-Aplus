# Isolated publish native diagnosis

Date 2026-12-06. B1b remains BLOCKED; Gazebo qualification was not reopened after run_08 FAIL. All experiments below use topic /diagnostic/zero_cmd, ROS_DOMAIN_ID=213 and zero Twist; no Gazebo simulator/controller or robot is present.

## Results

- ROS publisher depth 1 reliable + receiver depth 10, timer 20 Hz and status callback 100 Hz: 3571 publishes in 30 s, max measured interval 0.576060 ms, receiver 3568. No stack trigger.
- Added Gazebo Transport clock callback ~1 kHz, separate partition: 3570 publishes, max 0.432754 ms, 29754 clock callbacks, receiver 3569. No stack trigger.
- These are two isolated conditions, not equivalent to the full supervisor/bridge/simulator. Count differences involve different observation-window/lifecycle boundaries; message loss cannot be inferred. There is no evidence ruling out FastDDS, Gazebo callbacks or scheduling in the full system.

The observer uses mmap to observe an ongoing publication without waiting for logger flush, reads /proc syscall/wchan and grants ptrace permission to exactly one helper PID/start ticks/boot ID. Yama is unchanged. Sampling 5 ms, trigger >50 ms. The record interval in the fixture includes writing state to mmap before publish and must not be treated as a pure middleware measurement like production direct timestamps.

## Stack capture validation

capture_smoke intentionally inserts a 200 ms usleep after the 100th publish (diagnostic fixture, no production changes). Trigger after 50.631 ms, eu-stack exit0; sender TID has clock_nanosleep -> __nanosleep -> usleep -> ffi_call. Both sender/receiver exit0. This is a PASS for the capture mechanism; it is NOT a reproduction of the middleware fault. Ptrace pauses the thread, so latency after capture is affected and is not used as acceptance stopping time.

Evidence: ai/evidence/isolated_publish_native/comparison.json; run_01/; run_gz_clock_01/; capture_smoke/trigger.json, native_stack.txt, verification.json. fixture*.py, observe*.py and run*.sh are retained unchanged for reproduction.

## Next steps

Use the verified capture mechanism on the actual supervisor in a diagnostic disarmed fixture; never arm if the watchdog faults. The native stack of the production 294.369 ms event remains UNOBSERVED. Do not change QoS, executor or safety limits based on hypotheses. Historical 304.510 ms remains UNRESOLVED.

Production source is unchanged in this round. The latest production regression is 208 pytest PASS and two ROS package builds PASS from trace_queue_contention; do not record them as rerun results in this round. The new diagnostic scripts received separate py_compile and git diff --check checks.


## Actual supervisor and full disarmed session

actual_supervisor_01 (synthetic fixture, no simulator/controller): 3565 zero publishes; max interval 9.962123 ms, thread CPU 9.307399 ms; no native capture trigger, both processes exit0. This is not acceptance for the full configuration.

actual_disarmed_native/run_01 uses the actual supervisor + ROS/Gazebo bridge/world without calling arm: 438 zero publish_return, max direct interval 11.134566 ms, no watchdog expiry, observer/child exit0. The diagnostic wrapper records call state in mmap and rejects every nonzero command. Native capture did not trigger because no call was pending >50 ms. The fault was not reproduced.

However, the supervisor summary records dropped=2, completed=true. TRACE COMPLETENESS FAIL; this run does not count as a strict PASS or qualification. The queue change that chooses to drop when the mutex is busy may reduce completeness; the reason for each drop (full or mutex busy) has not been recorded separately, so the exact cause cannot be inferred from the total 2. The producer queue needs correction/verification to avoid waiting for the writer mutex while retaining records under nominal load; do not relax the dropped=0 criterion. No further Gazebo runs occurred after this finding.

Evidence: ai/evidence/actual_disarmed_native/run_01/diagnostic_result.json, supervisor.jsonl.summary.json, proc_observer_summary.json, bridge binary, watchdog traces and diagnostic/sitecustomize.py. Historical files are retained. The native stack of the actual stall remains UNOBSERVED, B1b BLOCKED. Production source is unchanged in this round; only scripts/evidence were added. Do not use a fixture pass as evidence that the root cause is resolved.
