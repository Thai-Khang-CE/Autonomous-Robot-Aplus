# B87–B92: Command Delivery Latency Analysis

**New status 2026-12-08:** the WSL clock-rate conflict was measured/corrected; 10/10 strict zero-only and bounded PPO/SAC/fault/fallback tests PASSed on the documented profiles. Historical 304.510ms/318.592ms/rclpy root causes remain UNRESOLVED. [Current report and limitations](wsl_clock_rate_remediation.md). Decisions below are historical investigation results and have not been relabeled using new PASS results.


## Conclusion: BLOCKED

`policy_checked_10` recorded watchdog `expired`, command age 304.510 ms, simulation time 3.721 s, paused=0 at monotonic wall time around 23259.3. The watchdog received stop event `preflight-49770` at wall time 23260.392486, after expiration. The watchdog kept wheel targets at zero.

`preflight_final_commands.csv` records zero at 23255.47138036 and then 23260.399229453, 4.928 s apart. These are observer receipt times, not supervisor publish times; the harness executor may have been blocked. It cannot be concluded that the supervisor stopped publishing. There are no per-message sequence/timestamps at supervisor publish, ROS-Gazebo bridge, Gazebo receive, or lease refresh. Zero Twist messages cannot be uniquely matched by payload.

| Event | Clock/domain | Evidence and limitation |
|---|---|---|
| Last refresh, estimated | Gazebo monotonic | expiration 23259.3 minus age .304510 ≈23258.99549; wall log is rounded, no sequence |
| Observer received zero | Probe monotonic | 23255.47138036, then 23260.399229453; not a publish trace |
| Stop-request trigger | No correlated trigger log | Not established exactly; `preflight_stop_event.json` was not created because the assertion failed first |
| Expiration | Gazebo monotonic | 23259.3, age 304.510 ms, sim 3.721 s |
| Downstream stop event | Gazebo monotonic | 23260.392486; later status around sim 4.103 s |
| Shutdown | ROS log wall epoch | SIGINT around 1796195784.966; not arithmetically compared with monotonic |
| Lifecycle | process logs | cleanup after FAIL; no bridge restart observed before expiration |

Watchdog `wall` and `sim` are recorded separately. ROS launch epoch differs from monotonic and is not cross-subtracted. Per-process boot IDs were not recorded; therefore, cross-process monotonic comparability is not yet proven. The cause could be at publisher, DDS/bridge, Gazebo receipt, watchdog processing, or scheduling; evidence does not distinguish these. No speculative code change was made.

## B87 instrumentation delta

`ai/src/robot_aplus_rl/command_trace.py` and `ros_command_supervisor.py` now enqueue nonblocking trace events for timer start/end, local `/cmd_vel` publish call/return, downstream status, arm, stop and shutdown. Records include monotonic nanoseconds, Linux boot ID, PID and a supervisor-local sequence; timer events also include elapsed interval and simulation time. A standalone writer smoke test emitted two JSONL records with matching boot ID/PID and increasing monotonic stamps. This validates serialization/append plumbing only; it does not validate ROS publication or cross-process correlation. `ros2 trace` is unavailable in the installed Jazzy CLI (the `trace` verb is not registered).

No Gazebo watchdog/bridge receipt logger was added, so Part B instrumentation is incomplete. No Gazebo/preflight reproduction was run after this change.

## B87 instrumentation results

Python supervisor and Gazebo watchdog logging were connected into the trace in `instrumentation_zero_4` (separate partition/domain). Both record `CLOCK_MONOTONIC`, the same Linux boot ID `37d1b6c8-882d-4b4b-bc64-c50ee431c98c`, separate PIDs, and gap-free local sequences. Overlapping timestamps in the same boot confirm a shared WSL-kernel clock domain; sim time is recorded separately in `sim_ns`.

- Supervisor: 399 publish call/return events; median publish interval 19.815 ms, maximum 52.761 ms. 181 timer callbacks; maximum interval 52.558 ms, maximum execution 3.204 ms. Maximum publish call-to-return was 1.317 ms.
- Watchdog: 93 command receives and 93 lease refreshes. Maximum receive gap 103.419 ms; maximum refresh gap 103.063 ms; maximum lease age before refresh 103.420 ms. No expiration. Trace drop summary `dropped=0` and sequence gaps 0.
- Zero preflight script PASSed; final command CSV has 1 observed row and no nonzero command. Full script log/trace: `ai/evidence/subscription_recovery/instrumentation_zero_4/`.

The watchdog's local event sequence and mutex around the callback allow each receive event to be mapped to the following refresh within that callback (adjacent sequences/no gaps were verified). There is no end-to-end message ID to match each ROS publish to a Gazebo receive. Observed ROS publish count (399) differs from Gazebo receive count (93); this alone cannot establish bridge drop/coalescing because the bridge was not instrumented. **Bridge timestamp remains UNOBSERVED.** Thus, this trace confirms no sender/receiver gap near 300 ms in this newer run, but does not explain the historical 304.510 ms run.

Two earlier instrumentation runs are retained: runs 2/3 showed sequence drops and Gazebo shutdown aborts because the logger thread was not joined; logger lifecycle was corrected after those failures. No raw files were deleted.

The final set has two zero-only runs meeting harness conditions: `instrumentation_zero_4` verifies a clean publish/receive/refresh chain, and `instrumentation_zero_5` verifies stop-event ID recording. Run 5 had no expiry, but the supervisor trace missed one `publish_return` during shutdown, so only run 4 is used for interval/complete-log statistics. This is not 10-run reliability acceptance. Runs 2/3 traces show SIGABRT due to logger thread lifecycle and are retained as failed instrumentation evidence.

## Re-analysis of 399 publishes in instrumentation_zero_4

Same boot 37d1b6c8-882d-4b4b-bc64-c50ee431c98c and Linux monotonic clock. Launch recorded bridge PID 1185 receiving ROS `/cmd_vel` of type geometry_msgs/msg/Twist and forwarding to `/model/robot_aplus/cmd_vel` of type gz.msgs.Twist. Watchdog is in Gazebo PID 1183. ROS snapshot recorded one publisher, `command_safety_supervisor`, PID 1326, GID 010ffb462e05a19f0000000000001a03. Bridge and Gazebo exited cleanly in this run.

| Monotonic time window (ns) | Supervisor publish called / returned | Watchdog receive / refresh recorded |
|---|---:|---:|
| Before first receive 1742533550796 | 1 / 1 | 0 / 0 |
| From first receive to last, inclusive, 1747131289107 | 92 / 92 | 93 / 92 |
| From last receive to before stop 1747142899481 | 0 / 0 | 0 / 1 |
| From stop onward | 306 / 306 | 0 / 0 |

Before stop, there were 93 completed publishes and 93 refreshes. After stop, the supervisor continued sending zeros. `OnCommand` checks the latch and returns before the `command_receive` trace record. The total difference of 306 is explained by the event-recording boundary. Any watchdog callbacks entered after the latch are outside the logger's statistics. Inter-event gaps show each process's processing cadence. Twist has no cross-bridge identifier to infer per-command delay. The callback `sim_ns` field in the old data changed only on reset, so this analysis uses monotonic time only.

Window alignment data is in `ai/evidence/subscription_recovery/bridge_delivery/historical_alignment.json` and the CSV in the same directory. For `policy_checked_10`, the only measurement at expiration remains watchdog command age 304,510 ms. The later stop receipt and 4,928 s observer gap do not locate the delayed stage.

### Diagnostic bridge result 1.0.25

In a separate strict run, the supervisor completed 441 zero publishes. Bridge PID 2505 recorded 418 callbacks. Every callback completed conversion and Gazebo Publish returned true. There were 24 ROS publishes completed before the first bridge callback even though the bridge subscription had been created. The interval from first publish to first callback was about 1,151 s. The count difference appears in the startup window before the bridge's first ROS callback. DDS endpoint matching time and individual message identity were not recorded. After the first watchdog receive through the end of the session, per-window supervisor and bridge counts matched. Before latch, the watchdog recorded 104 receives and 104 refreshes. After stop, the bridge continued forwarding 314 zero commands and the watchdog returned via its pre-trace branch. This localizes the count difference in the new run. The historical trace lacks the corresponding markers needed to attribute the 304.510 ms expiration to the same behavior.

## Startup/pre-arm qualification update

The newer strict_1 run in ai/evidence/startup_readiness FAILed before arm at command age 300,506 ms. The supervisor rejected the sole arm request because downstream state had expired. Publish sequence 5 had a call-to-return interval of 318,592 ms; bridge callback interval was 365,655 ms. The batch stopped at run 1. Six new tests corrected stale-source watchdog readiness; all 155 pytest and two ROS package builds PASSed. Gate 1 remains BLOCKED. Historical 304,510 ms remains UNRESOLVED. See command_startup_readiness.md and prearm_reliability_qualification.md to distinguish the readiness correction, the new runtime failure, and checks not yet run.

## CPU and wall-time diagnostic cycle

See runtime_latency_analysis.md and ai/evidence/runtime_latency. Wording about the bridge in the old startup failure was corrected. 365,655 ms is the interval between callback entries; the following callback itself took only 0,111 ms. The new cycle had two instrumentation fixtures and one strict zero-only PASS, with explicit arm accepted using downstream status about 23,464 ms old. Maximum strict lease age was 206,277 ms. 155 pytest and two ROS builds PASSed on the current code. The old runtime cause and historical 304,510 ms expiration remain UNRESOLVED. Gate 1 is BLOCKED for motion; the separate 10-run sequence was NOT RUN. No runtime correction has been applied.


## Qualification and lifecycle update

A new zero-only attempt at ai/evidence/prearm_qualification_finalized stopped at run_02: run_01 fully PASSed, run_02 FAILed lifecycle/evidence, run_03–10 NOT RUN. Maximum lease age run_01 114,420 ms, run_02 140,857 ms; no expiry recorded; no nonzero commands. Run_02 launch returned 2, a Gazebo orphan remained, and the watchdog summary was missing, so Gate 1 is BLOCKED. This is not classified as watchdog failure during the armed window. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. See evidence_finalization_verification.md. After the failure, the cleanup helper was fixed offline to wait for the full active process group; 161 pytest and two ROS builds PASSed, py_compile/diff-check PASS. Integration was not rerun after the fix; no commit or motion occurred.


## No-command runtime probe after the request to continue

See shutdown_runtime_verification.md and ai/evidence/shutdown_runtime_diagnosis. Two probes without supervisor/arm/velocity publisher verified Gazebo/watchdog shutdown and group cleanup. Public launch events in probe 02 also recorded robot_state_publisher exit -2 after teardown. Harness summary PASS is insufficient for strict clean-exit acceptance: independent review recorded FAIL and stopped further Gazebo runs. No pre-arm watchdog fault or nonzero command occurred. Gate 1 is BLOCKED; new qualification and motion were NOT RUN. Current-turn results: 161 pytest, two ROS builds, py_compile, and diff-check PASS. Historical latency and Gazebo hang/code 2 remain UNRESOLVED; no production code or historical evidence was modified in that turn.


## Verified single shutdown-owner correction

See shutdown_owner_verification.md and ai/evidence/rsp_signal_diagnosis. Native RSP evidence proved group SIGINT created three delivery paths (harness, timeout, ROS CLI), while the leader had only one. The harness was corrected to use pidfd_send_signal on the verified CLI child, retaining GNU timeout/group fallback and all safety limits. 168 pytest, two ROS builds, native single-delivery proof, and independent fallback PASSed. One strict zero-only integration on the real configuration PASSed, with maximum lease age at receive 128,815 ms; all commands zero, correlated stop, trace drop0, and all children exited cleanly. The initial prefix-configuration error is retained separately; it was rejected before ROS/Gazebo, and no runtime retry occurred. Historical failures remain UNRESOLVED. A 10/10 qualification or motion on the corrected build had not been run at the time of this review.

## Supervisor shutdown evidence from the new qualification attempt

Trace `ai/evidence/prearm_shutdown_owner_qualification/run_01/supervisor.log` shows a cleanup error **after correlated stop**: SIGINT interrupted `rclpy.spin`; the `finally` branch passed `rclpy.ok()` and then `_publish(Velocity())` called `count_publishers()` on an invalid context, raising `RCLError`. Because the exception escaped before the trace writer closed, the validator had no Python summary. This establishes a lifecycle/evidence-completeness error for this run; it does not identify the source of older latency events or prove that the bridge or watchdog was delayed.

In the same run, 474 publish-call/return pairs were all zero, maximum Gazebo watchdog receive age was 109.191 ms, correlated stop `preflight-459` was acknowledged, watchdog summary had 230 events/dropped=0/no expiration recorded. Because the Python summary is missing, the Python tail is not considered complete. Qualification result FAIL; subsequent runs NOT RUN. The teardown correction has only offline regression evidence so far, with no production trace after the fix. Historical 304.510 ms expiration and 318.592 ms publish latency remain UNRESOLVED.

## New command-path/lifecycle run after cleanup correction

In `ai/evidence/postfix_shutdown_qualification_guarded/run_01`, the complete supervisor summary confirms all 472 publish call/return pairs were zero, dropped=0. The watchdog trace recorded 114 receives and 114 refreshes; maximum `command_age_ms` was 124.050 ms, with no `watchdog_expired` record. Stop event `preflight-644` trigger/received/ack were recorded separately. No movement is inferred; final command and wheel target remained zero.

Supervisor SIGINT cleanup integration: exit 0, Python trace complete with 1937 records/dropped=0. This confirms the check-then-use cleanup correction in one runtime integration. The overall strict run still FAILed: the Gazebo server did not finish shutting down; bridge/RSP children exited, but gz-1 did not terminate after SIGINT and SIGTERM, and the harness fallback sent SIGKILL after 7 s. Launcher returned -9 and the watchdog plugin emitted no Stop summary. This lifecycle issue blocks the gate; the cause inside Gazebo shutdown is unknown. Grace and watchdog threshold were not changed, and this is not attributed to historical 304.510 ms/318.592 ms incidents.


## Gate 1 verification update

See [the lease-expiration timeline and observer result](policy_integration_resolution_2026-12-06.md). Run 06 showed a blocked publish and interrupted bridge callbacks on the same clock. The specific cause of the 304,510 ms event remains UNRESOLVED.
