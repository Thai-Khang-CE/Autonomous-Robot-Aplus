# B87–B92: watchdog refresh verification

**New status 2026-12-08:** WSL clock-rate conflict has been measured/corrected;10/10 strict zero-only and bounded PPO/SAC/fault/fallback PASS on the explicitly recorded profiles. Historical304.510ms/318.592ms/rclpy root causes remain UNRESOLVED. [Current report and limitations](wsl_clock_rate_remediation.md). The decisions below are historical records of the investigation and are not relabelled by the new PASS.


Source: `ai/evidence/subscription_recovery/policy_checked_10/` (launch, watchdog, supervisor, endpoint/owner snapshots, clock, command CSV and Gazebo topic snapshots).

- Timeout remains **300 ms**. The watchdog emitted `expired` at age 304.510 ms, sim 3.721 s, paused=0; wheel targets zero.
- The CSV contains only zero commands but no sequence ID; a payload cannot be tied to a specific lease refresh.
- The ROS snapshot shows one `/cmd_vel` publisher, `command_safety_supervisor`; Gazebo snapshots show one publisher on the checked topics. A snapshot does not prove continuous ownership or receipt.
- Stop event `preflight-49770` arrived after expiration; the fail-closed latch remained engaged.
- There is no correlated trace at ROS publish, bridge output, Gazebo callback and watchdog lease refresh yet. Delay has not been separated by stage.

The previous strict series `policy_checked_1..10`: **9 PASS / 1 FAIL**. No further run was executed because failure is the safety stopping point. The 0.85 s stop threshold was not measured in zero-only preflight and remains unchanged.

Instrumentation needs to record CLOCK_MONOTONIC, PID, boot ID, sequence/counter, simulation timestamp, state and event at supervisor publish/timer, bridge if observable, Gazebo receive, watchdog refresh/expiration, arm/disarm/stop. For Twist without a sequence, use a side-channel only if correspondence order is verified; do not match by zero payload. The logger needs a bounded queue/async flush to avoid blocking the safety callback and to preserve the buffer on abnormal process termination.

## Instrumentation check in B87

Sender-side async trace was added to supervisor timer, publisher call/return, arm/stop and downstream status. Standalone JSONL smoke: PASS for monotonic_ns, boot_id, PID, local sequence and append. Actual ROS/Gazebo sender-to-receiver path: NOT RUN. Watchdog and bridge instrumentation is absent; `ros2 trace` unavailable. The current data is therefore insufficient to open preflight.

## Complete zero-only instrumentation run

`instrumentation_zero_4` PASS: 93/93 `command_receive` events have 93 `lease_refresh` events, sequence 1..188 continuous (188 events total including configure/stop); `watchdog_trace_summary dropped=0`; no watchdog expiration. Monotonic timestamps share the same boot ID as 399 supervisor publish events. `command_receive` stores lease age immediately before refresh; max 103.420 ms. `lease_refresh` is recorded after updating `received_`, age=0. Simulation timestamp/epoch are separate.

The Gazebo plugin trace writes asynchronously through a writer thread and bounded queue. The queue mutex protects only enqueue/swap; file I/O is outside the safety callback. The queue has a hard cap of 4096 and drop counters; sequence gaps/drop summary are used to reject incomplete traces. Clean shutdown evidence: `watchdog_trace_summary ... dropped=0`, no SIGABRT in run 4. Earlier runs 2/3 aborted because the destructor had not joined the writer; they are preserved as evidence of the instrumentation error.

The supervisor trace does not carry an ID through Twist. Do not pair zero payloads. Bridge forwarding events are not instrumented; the boundary is unobserved. The ROS `ros2 trace` command is not installed/registered. Interval analysis can therefore exclude a large sender publish gap in run 4 and confirm downstream receive/refresh remained below the threshold; it cannot separate DDS from the bridge.

Additional run `instrumentation_zero_5`: event `stop_request_received` records the correct `preflight-523`; 94 command receives / 94 lease refreshes; max receive gap 124.171 ms; zero expiration; sequence gaps 0. Watchdog trace summary `dropped=0`. The run 5 supervisor logger has one publish call without a return in the shutdown trace, so run 4 remains the primary completeness source.

### Direct bridge verification

In probe_lifecycle, 413 callbacks completed all six timestamps. In strict, 418 callbacks completed all six timestamps. Both runs have continuous bridge sequences, share the same boot ID with the other two processes, and ROS shutdown callbacks and launch confirm clean process exit. The recorder uses preallocated shared memory. The six timestamps take a mean of 1,56–3,41 µs in the microbenchmark. In strict, actual callback time has a median of 151 µs and a maximum of 3,260 ms. Added overhead for the entire simulation system has not been measured in a controlled comparison. Maximum lease ages were 147,410 and 113,266 ms respectively. The watchdog reports dropped=0.

Strict records maximum pre-stop gaps of 75,127 ms at the supervisor, 57,069 ms at the bridge callback, 57,011 ms at Gazebo Publish return, 113,264 ms at watchdog receive and 113,224 ms at refresh. The maxima may belong to different times. Window-aligned CSV, binary trace, parser and original logs are in ai/evidence/subscription_recovery/bridge_delivery.

The first probe stopped before the supervisor because PATH lacked gz. probe_verified had 433 complete callbacks but did not record the handle destructor although launch confirmed clean bridge exit. probe_lifecycle additionally used a ROS shutdown callback to verify termination. The measurement files preserve both unsuccessful attempts. An independent _exit(73) test confirmed that the six written records remained readable after abnormal process exit.

## Startup/pre-arm qualification update

New run strict_1 in ai/evidence/startup_readiness FAIL at command age 300,506 ms before arm. The supervisor rejected the single arm request because downstream had expired. Publish sequence 5 had a call-to-return interval of 318,592 ms, bridge callback interval 365,655 ms. The series stopped at run 1. Six new tests correct stale-source watchdog readiness; all 155 pytest and two ROS package builds PASS. Gate 1 remains BLOCKED. The historical 304,510 ms failure remains UNRESOLVED. See command_startup_readiness.md and prearm_reliability_qualification.md to distinguish the readiness correction, new runtime failure and checks not yet run.


## Qualification and lifecycle update

The new zero-only attempt in ai/evidence/prearm_qualification_finalized stopped at run_02: run_01 full PASS, run_02 lifecycle/evidence FAIL, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, no expiration recorded; no nonzero. Run_02 launch return 2, orphaned Gazebo and missing watchdog summary leave Gate 1 BLOCKED. This is not treated as a watchdog failure in the armed window. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. See evidence_finalization_verification.md. After failure, the cleanup helper was fixed offline to wait for the entire active process group; 161 pytest and two ROS builds PASS, py_compile/diff check PASS. No integration rerun after the fix, no commit or motion.
