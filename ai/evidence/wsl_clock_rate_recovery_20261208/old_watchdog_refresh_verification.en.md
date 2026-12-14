<!-- English translation; original record unchanged. Source: ai/evidence/wsl_clock_rate_recovery_20261208/old_watchdog_refresh_verification.md; SHA256: 0c58e3c5e2bbe8c0a5523dded7b29c92b07118e8dc4c2471fb24fba0a093b3db -->

# B87–B92: watchdog refresh verification

Source: `ai/evidence/subscription_recovery/policy_checked_10/` (launch, watchdog, supervisor, endpoint/owner snapshots, clock, command CSV and Gazebo topic snapshots).

- Timeout remains **300 ms**. The watchdog emitted `expired` at age 304.510 ms, sim 3.721 s, paused=0; wheel targets zero.
- The CSV contains only zero commands but no sequence ID; a payload cannot be tied to a specific lease refresh.
- The ROS snapshot shows one `/cmd_vel` publisher, `command_safety_supervisor`; Gazebo snapshots show one publisher on the checked topics. A snapshot does not prove continuous ownership or receipt.
- Stop event `preflight-49770` arrived after expiration; the fail-closed latch remained engaged.
- There is no correlated trace at ROS publish, bridge output, Gazebo callback and watchdog lease refresh yet. Delay has not been separated by stage.

The preceding strict sequence `policy_checked_1..10` ended **9 PASS / 1 FAIL**. No additional run followed because the failure was the safety stop point. The 0.85 s stop threshold is neither measured in zero-only preflight nor changed.

Instrumentation must record CLOCK_MONOTONIC, PID, boot ID, sequence/counter, simulation timestamp, state and event at supervisor publish/timer, bridge where observable, Gazebo receive, watchdog refresh/expiration, arm/disarm/stop. Twist has no sequence; use a side channel only after ordered correspondence is verified, never zero-payload matching. Logging requires bounded queues/async flushing to avoid blocking safety callbacks and preserve buffers after abnormal process exit.

## Instrumentation check in B87

Sender-side async tracing was added to the supervisor timer, publisher call/return, arm/stop and downstream status. Standalone JSONL smoke: PASS for monotonic_ns, boot_id, PID, local sequence and append. Actual ROS/Gazebo sender-to-receiver path: NOT RUN. Watchdog and bridge instrumentation is absent; `ros2 trace` unavailable. Therefore the current data is insufficient to open preflight.

## Complete zero-only instrumentation run

`instrumentation_zero_4` PASS: 93/93 `command_receive` events have 93 `lease_refresh` events, contiguous sequence 1..188 (188 total including configure/stop), `watchdog_trace_summary dropped=0`, no watchdog expiration. Monotonic timestamps share a boot ID with the 399 supervisor publish events. `command_receive` records lease age immediately before refresh, maximum 103.420 ms. `lease_refresh` follows the `received_` update and records age=0. Simulation timestamp/epoch are separate.

The Gazebo plugin trace writes asynchronously through a writer thread and bounded queue. The queue mutex protects only enqueue/swap; file I/O is outside the safety callback. The queue has a hard cap of 4096 and drop counters; sequence gaps/drop summary are used to reject incomplete traces. Clean shutdown evidence: `watchdog_trace_summary ... dropped=0`, no SIGABRT in run 4. Earlier runs 2/3 aborted because the destructor had not joined the writer; they are preserved as evidence of the instrumentation error.

Supervisor tracing carries no ID through Twist. Do not match zero payloads. Bridge forwarding is not instrumented and remains an unobserved boundary. ROS `ros2 trace` is not installed/registered. Interval analysis can therefore exclude a large sender publish gap in run 4 and confirm downstream receive/refresh intervals below threshold, but cannot separate DDS from bridge delay.

Additional run `instrumentation_zero_5`: `stop_request_received` correctly records `preflight-523`; 94 command receives / 94 lease refreshes; maximum receive gap 124.171 ms; zero expirations; 0 sequence gaps. Watchdog summary `dropped=0`. Run 5 supervisor logging missed one publish return during shutdown, so run 4 remains the primary completeness source.

### Direct bridge verification

In probe_lifecycle, 413 callbacks completed all six timestamps. In strict, 418 callbacks completed all six timestamps. Both runs have continuous bridge sequences, share the same boot ID with the other two processes, and ROS shutdown callbacks and launch confirm clean process exit. The recorder uses preallocated shared memory. The six timestamps take a mean of 1,56–3,41 µs in the microbenchmark. In strict, actual callback time has a median of 151 µs and a maximum of 3,260 ms. Added overhead for the entire simulation system has not been measured in a controlled comparison. Maximum lease ages were 147,410 and 113,266 ms respectively. The watchdog reports dropped=0.

Strict pre-stop maximum intervals: 75.127 ms at the supervisor, 57.069 ms at bridge callback, 57.011 ms at Gazebo Publish return, 113.264 ms at watchdog receive and 113.224 ms at refresh. These maxima can occur at different times. Aligned-window CSV, binary trace, parser and original logs are under ai/evidence/subscription_recovery/bridge_delivery.

The first probe stopped before the supervisor because PATH lacked gz. probe_verified had 433 complete callbacks but did not record the handle destructor although launch confirmed clean bridge exit. probe_lifecycle additionally used a ROS shutdown callback to verify termination. The measurement files preserve both unsuccessful attempts. An independent _exit(73) test confirmed that the six written records remained readable after abnormal process exit.

## Startup/pre-arm qualification update

The newer strict_1 run in ai/evidence/startup_readiness FAILed before arm at command age 300,506 ms. The supervisor rejected the sole arm request because downstream state had expired. Publish sequence 5 had a call-to-return interval of 318,592 ms; bridge callback interval was 365,655 ms. The batch stopped at run 1. Six new tests corrected stale-source watchdog readiness; all 155 pytest and two ROS package builds PASSed. Gate 1 remains BLOCKED. Historical 304,510 ms remains UNRESOLVED. See command_startup_readiness.md and prearm_reliability_qualification.md to distinguish the readiness correction, the new runtime failure, and checks not yet run.

## Qualification and lifecycle update

A new zero-only attempt at ai/evidence/prearm_qualification_finalized stopped at run_02: run_01 fully PASSed, run_02 FAILed lifecycle/evidence, run_03–10 NOT RUN. Maximum lease age run_01 114,420 ms, run_02 140,857 ms; no expiry recorded; no nonzero commands. Run_02 launch returned 2, a Gazebo orphan remained, and the watchdog summary was missing, so Gate 1 is BLOCKED. This is not classified as watchdog failure during the armed window. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. See evidence_finalization_verification.md. After the failure, the cleanup helper was fixed offline to wait for the full active process group; 161 pytest and two ROS builds PASSed, py_compile/diff-check PASS. Integration was not rerun after the fix; no commit or motion occurred.
