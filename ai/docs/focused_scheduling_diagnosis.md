# Focused scheduling diagnosis before pre-arm

## Results and decision

Gate 1 BLOCKED. Exactly one strict zero-only run was performed. The run stopped at the ROS owner check before arm. The snapshot records one /cmd_vel endpoint with node _NODE_NAME_UNKNOWN_, so command_safety_supervisor ownership could not be confirmed. No retry and no ownership logic changes. End-to-end reset/re-arm NOT RUN after this failure. Historical 304,510 ms and the 318,592 ms publish interval remain UNRESOLVED.

No runtime correction in this round. New changes are only data collection and analysis scripts. Insufficient evidence to propose 10-run qualification.

## Instrumentation boundaries and execution context

The supervisor calls rclpy.spin, default SingleThreadedExecutor, mutually exclusive default callback group. The timer uses a steady clock at 50 ms. _publish creates Twist, increments the sequence, reads graph publisher count and creates fields before cmd_vel_publish_call. trace_event reads thread CPU and monotonic then enqueues to the queue. Only then does it call rclpy publisher.publish, followed by trace_event for return. Elapsed call-to-return includes the remaining enqueue/logging after the call timestamp, publish handle, Python/native binding and scheduling during the interval. The entire interval is not treated as CPU execution in RMW.

ROS Jazzy publisher.py uses with self.handle then calls native __publisher.publish(msg). No lock acquisition, native stack or GIL ownership trace yet. The bridge uses rclcpp::spin, with the callback observed on the main thread in existing data. ROS conversion and Gazebo Publish have separate boundary markers, a binary row of five uint64. Thread CPU is measured within each thread, CLOCK_MONOTONIC compared within the same Linux boot. CPU/wall reads are not atomic, with discrepancies in short samples.

Historical startup_readiness/strict_1 has supervisor publish sequence 5 elapsed 318,591906 ms. Bridge callback entry interval 365,654517 ms. The immediately following callback executes for only 0,111339 ms. CPU time and native wait source of the old failure were not measured. There is temporal overlap, with no message ID to match the sequence to the callback exactly.

## Attempted scheduler tracing and demonstrated limitations

WSL kernel 6.18.58.1 has sched_switch, sched_wakeup, sched_wakeup_new. Root created a private ftrace instance, trace_clock mono and a separate buffer, without changing global tracing configuration. The recorder enabled only events with dynamic supervisor and parameter_bridge PID/TID filters in partition robot_aplus_qualification_latency_strict. Raw trace, filter updates and per-CPU counters are retained. The instance had events disabled, tracing stopped and was deleted after collection.

Scheduler data has only 27 lines and does not contain supervisor thread 850. Containerd lines appear because the filter matches the same PID numbers in another namespace. namespace_probe.py confirms that the same process has local PID 519, while trace_marker records kernel PID 14527. The distro PID namespace is pid:[4026532398]. Therefore the local-PID filter does not confirm scheduling of the target processes. Zero overrun in the stats file does not make this data sufficient for cause attribution.

This is an observability error in the diagnostic script documented in this round. There is no kernel TID mapping for the terminated processes. No data is available to divide the old failure's elapsed time into runnable queue wait, sleep/blocking, futex or GIL. Under the one-focused-cycle and first-failure limit, simulation was not rerun to collect a new mapping.

The /proc sampler in strict/resources.jsonl records thread state, schedstat, wchan, PSI, resources from the same boot. Its 100 ms frequency limits detection of short waits. It does not replace sched_switch or locate a native lock. CPU saturation, middleware blocking, Python GIL, executor interference and rendering contention remain hypotheses. No executor, QoS or watchdog changes.

## Strict zero-only outcome

The owner_at_gate snapshot at monotonic 9548,275194805 s records one final publisher, GID 010ffb465203bf350000000000001a03, node/namespace unknown. Supervisor PID 850 was alive at the snapshot. At the same time the candidate owner was policy_navigation_probe. The system stopped because owner identity was unconfirmed, not because multiple publishers were detected. Node name unknown may be related to discovery, but the trace has not proven that mechanism.

The supervisor completed 57 publish call/returns, all payloads zero. Publish median wall 0,176076 ms, max 0,703729 ms and CPU of the largest sample 0,703369 ms. No arm_transition. The watchdog did not record wheel_targets_zero=false. The last publish return was at 9548,274068494 s. The watchdog expired at 9548,575290083 s with age 300,055 ms, about 300,095 ms after the owner check and about 301,222 ms after final publish. Thus the new expiration occurred after abort/cleanup when the supervisor stopped refreshing. It is not attributed as a publish failure while armed. The strict run still has owner gate FAIL.

There was no proactive explicit stop request before the assertion, so cleanup lease expiry is the observed fail-closed behavior. The report does not turn the strict run into PASS because cleanup worked.

## Readiness verification and regression

155 pytest PASS in ai/evidence/scheduling_diagnosis/pytest.log. The current test suite includes stale source 400 ms, pre-epoch stamps, future/NaN/missing/duplicate timestamps, and a valid timestamp allowing explicit arm offline. This round's runtime did not reach service arm. Fresh explicit zero-only arm in runtime_latency/strict remains evidence from the previous round and is not counted as a current test. Current-code reset/re-arm NOT RUN because the owner gate failed.

Within the same WSL simulation boot, the wall watchdog is steady_clock and the supervisor monotonic. Boot IDs in event logs are retained. ROS status currently contains no boot ID or global epoch token, so deployment outside the same kernel has not been verified. Epoch timestamp-boundary logic remains unchanged.

Two ROS packages build PASS, py_compile PASS, git diff --check PASS. regression.exit records exit 0. Exact commands are in regression.sh and run.sh. run.sh runs only strict with domain 96, the candidate endpoint publishes no command and there is no auto-arm. The root scheduler invocation uses scheduler.py with the scheduler directory and partition stated above. New data-collection scripts also underwent py_compile in the final review.

## Overhead and Git state

The ftrace filter used the wrong namespace, so there is insufficient basis to quantify overhead on the target. The sampler reads /proc and writes separate files outside the callback. Other threads matching kernel PIDs still produce events, so the tracing interference level has not been demonstrated. There is no healthy run used to declare the historical cause fixed. Work did not extend into another diagnostic cycle.

Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. No commit because the mandatory gate result is FAIL and scheduler evidence is incomplete. Exact status/diff in ai/evidence/scheduling_diagnosis/git-status.txt and git-diff-stat.txt. All previous evidence is preserved. The 300 ms watchdog threshold, 0,85 s emergency-stop, PPO/SAC motion and 10-run qualification were neither changed nor executed.
