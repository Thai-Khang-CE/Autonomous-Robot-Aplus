# B1b — Final Readiness and Arm Handoff Latency

## Scope and evidence

Continue the same Stage B1b work on branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. Reuse ROS Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3, the venv and overlay `arm_probe_verification_20261208`; install no packages and change no checkpoints. Validation world `open-validation-00-00`, LiDAR 20Hz simulation, caps 0.02m/s and 0.04rad/s. Each run used its own process/domain/partition.

Evidence: `ai/evidence/b1b_navigation_gate_current_20261208/`. Same boot ID `52dd9e54-ea03-480f-b64d-38c797ce6fe3`, `CLOCK_MONOTONIC`; simulation time is recorded separately. The Python trace has no clock field: the auditor compared source `time.monotonic_ns`, interpreter, provenance hash, and boot ID rather than assigning a fabricated field. Identical zero Twist messages were not matched by payload.

Do not change watchdog **300ms**, emergency stop **0.85s**, abort heartbeat **250ms**, policy window **0.8s**, or stopped-state dwell **0.20 simulation s**. Do not change QoS, executor, checkpoint, model source, or Overleaf.

## Confirmed readiness failure

PPO `ppo_01`, before the handoff fix, PASSed: 11 nonzero final commands, ground-truth displacement 5.304mm, stop Gazebo/odometry 7.436/27.082ms. Goal distance increased from 3.551056 to 3.551555m; this was smoke movement, **not navigation success**.

The next SAC run `sac_01` FAILed before arm. Supervisor and native traces showed:

| Event | Monotonic s |
|---|---:|
| Supervisor readiness observed as valid | 24181.934685 |
| Native arm client completed read-only warmup | 24182.247861 |
| Supervisor evaluated explicit arm | 24182.303659 |
| Last scan in supervisor, sim stamp 2.55s | 24181.869303 |

The readiness-to-arm delay was **368.974ms**, including **259.882ms** of warmup. The scan was stale by **434.356ms** at arm; downstream status was stale by only 35.845ms. Two adjacent supervisor decisions before/after arm had the same scan timestamp. `can_arm()` is required to reject data older than 300ms. All 253 final commands were zero, no watchdog expiry, no downstream arm; the supervisor correctly rejected it. Machine-readable analysis: `sac_01/prearm_failure_analysis.json`.

The harness placed warmup after the final freshness check. All native-client preparation was moved ahead of the final freshness-check loop; there is still one explicit arm, no retry/auto-arm. `prearm_sequence.json` records the actual ordering. The zero run after the change confirmed the ready client before final readiness and arm acceptance after about 13ms; however, that run FAILed later due to heartbeat and is preserved below.

LiDAR observer Gazebo/ROS receipt gaps in the SAC run were at most 593.016/560.806ms. Both callbacks were in the same Python observer process; neither is a sensor publication timestamp. Do not attribute the entire gap to Gazebo rendering, the bridge, or the GIL. The deeper cause of the gap has not been isolated.

## Directly measured handoff heartbeat failure

`zero_after_order_01` FAILed after arm because the harness main-thread heartbeat was interrupted for about 416ms. There were 121 final commands, all zero, maximum command-lease age 127.130ms, no watchdog expiry. The independent guard latched E-stop. This was the harness heartbeat limit of 250ms, distinct from the watchdog command lease of 300ms. This run lacks per-operation timing, so the entire gap cannot be attributed to fsync.

Wall time and thread CPU time were added to in-memory measurement and exported after stop/cleanup. `zero_timed_handoff_01` PASSed: each synchronous diagnostic receipt took 13–25ms, maximum heartbeat gap 107.635ms. Low CPU time cannot distinguish I/O wait, lock wait, and OS scheduling. In-memory timing records are not guaranteed to survive SIGKILL; raw guard/watchdog traces are logged separately.

Only diagnostic receipts were moved to an asynchronous writer; arm token and heartbeat/stop triggers remain on the control path. Controlled-clock fault injection confirmed that a synchronous 330ms pause expires the lease, whereas holding the writer does not block the main thread from refreshing it. Writer error, duplicate receipt, or missing export makes the entire run FAIL; they are not ignored. The payload snapshot is copied before enqueue; the old file is not replaced.

`zero_async_receipts_01` PASSed: metadata enqueue took 0.130–0.316ms; the writer still took 20–26ms to write, separate from the main thread; maximum heartbeat gap was 79.530ms. SAC `sac_async_receipts_01` PASSed bounded 0.8s motion, stopping in Gazebo/odometry in 52.823/81.764ms. But the next PPO run `ppo_async_receipts_01` still FAILed and provided **more specific causal evidence**:

| Event | Monotonic ns / duration |
|---|---:|
| Last good heartbeat began | 25326723023148 |
| `fsync(arm_token)` began | 25326791955271 |
| `fsync(arm_token)` ended | 25326969168551 |
| Time inside the fsync call | **177.213ms wall / 2.477ms thread CPU** |
| Next refresh began, lease age | 25326970141144 / **247.118ms** |
| Refresh ended and was rejected, lease age | 25326998095733 / **275.073ms** |

The guard detected lease expiration before the refresh completed. The native service and watchdog had actually armed at 25326974590434ns, while the harness local variable `downstream_armed` had not yet updated: local false is not evidence that the controller was unarmed. There was **one final nonzero command**, but all observed watchdog pose/target samples showed zero target and unchanged pose; this is insufficient moving-stop evidence for PASS. The run remains **FAIL**. Raw causal timeline: `ppo_async_receipts_01/heartbeat_fsync_causal_timeline.json`. Do not run the next scenario before fixing and repeating zero qualification.

The fsync call on the main thread consumed most of the remaining budget: this is the measured location of the delay in this run. Kernel I/O wait and descheduling cannot be separated; it is not attributed to a specific hardware fault. The repo/evidence was on ext4 `/dev/sdd`, not a p9 mount, in this run.

## Live arm-token correction

`arm_handshake.publish_arm_token()` writes the complete `arm` token followed by a newline, closes the file, then atomically renames it, with no fsync. The token is only control state for one session, used by the native client that has verified boot/process/epoch and a new output directory. After reboot, all authorization must become invalid; persisting a token through power loss must not restore authorization. Diagnostic receipts remain durably written by the writer; native arm/watchdog events retain their independent trace.

Keep token format, single-use handshake, and gates. Add a heartbeat refresh before the token; if the lease is lost or the final-command deadline is near, stop, issue no token, and do not retry arm. Unit tests check complete-before-visible, no fsync, partial writes not becoming a final token, and preservation of an old token.

Final regression for the correction: **421 pytest PASS**, one Axes3D warning; two ROS package builds PASS; py_compile and git diff --check PASS. Commands and exit codes: `prearm_order_correction/regression_live_arm_token/`.

## Live-token results

- `zero_live_arm_token_01`: PASS, 121 final commands all zero, maximum lease age 107.267ms, raw audit PASS.
- `ppo_live_arm_token_01`: PASS bounded 0.8s, 7 final nonzero commands, measured motion; stop in Gazebo 41.396ms / odometry 212.948ms; maximum lease age 119.655ms. Goal not reached.
- `sac_live_arm_token_01`: PASS bounded 0.8s, 9 final nonzero commands, measured motion; stop in Gazebo 25.000ms / odometry 193.478ms; maximum lease age 143.902ms. Goal not reached.

## Reliability and remaining blocker

The `reliability_live_arm_token/` batch stopped at run 4: **3 PASS / 1 FAIL / 6 NOT RUN**. No auto-retry. Run 4 had 92 final commands, all zero, with pose/targets remaining zero; runtime exited 0 and result.json says PASS, but the independent auditor rejected it because `watchdog.jsonl.summary.json` was missing. `simulation.cleanup.json` confirms SIGINT sent to the process group, then SIGTERM, and finally SIGKILL to Gazebo/watchdog PID **23850**. There is no evidence that the writer drained/joined. The original result.json is unchanged; the overall qualification run is **FAIL for teardown/evidence completeness**, and is not counted as 4 PASS.

The harness acceptance was corrected: missing summary, wrong PID/boot/counter, dropped record, or simulator requiring SIGTERM/SIGKILL makes the final result FAIL. Unit tests cover valid artifacts, missing summary, forced teardown, and dropped records. Integration has not been rerun after this acceptance correction; cleanup was not changed just to produce a green result.

A cooperative stop mechanism exists in a separate B1b fixture: `FixtureShutdown` receives a Transport request and emits Stop from the simulator update thread; the verifier waits for the exact PID to exit before signaling the launch owner. The validation world currently lacks this helper and the harness still uses generic group shutdown. Reusing the tested lifecycle path in the validation profile is **NOT RUN**. No stack was captured to identify the specific thread that kept Gazebo from exiting in run 4; therefore it is not described as a proven mutex deadlock.

**Reliability gate remains BLOCKED**; 10/10 has not been achieved on the final validation profile. The smoke-motion and stop PASS results above are separate results for that exact fingerprint and do not replace reliability or teardown acceptance.

## Decision and limitations

Two new mechanisms were identified/fixed: readiness became stale during client preparation, and fsync of the arm token delayed the main-thread heartbeat. No cause is claimed for the historical watchdog 304.510ms, publish 318.592ms, or rclpy RuntimeError. Original FAILs and traces remain intact.

Goal navigation, Nav2 loaded-profile qualification, the Stage C benchmark, and release assessment were not accepted by these smoke tests. Do not infer goal success or benchmark rates. Completion must use the latest results for the exact source fingerprint, not substitute a single PASS for missing steps.

## Regression after finalization checks

425 pytest PASS, both ROS package builds PASS, py_compile and git diff --check PASS, exit 0. Raw commands/exit codes: `prearm_order_correction/regression_trace_completion/`. Gazebo integration after adding acceptance finalization is NOT RUN: the batch stopped at a mandatory failure and lifecycle was not fixed. Do not treat the 421-test result from the earlier variant as final regression.

Run 04 had runtime exit 0 and original result PASS, but strict audit FAILed due to missing summary/forced teardown. `strict_failure_classification.json` records both labels according to their meanings; original result.json was not changed. The other six runs are NOT RUN. Raw events, CSVs, action/checkpoint identities, and successful/failed attempts are preserved.

The NumPy/OpenCV startup diagnostic is preserved in worker.log: an optional Atari-wrapper import of cv2 encountered an ABI warning with NumPy 2.5.4, then SB3 continued; the model loaded and inference was applied before/outside the handoff failure. This warning is not used as the cause of fsync or arm refusal, and the environment was not changed merely to clean up the log.


## Current update — shutdown and sender-timer gap, 2026-12-08

**B1b remains BLOCKED due to pre-arm runtime behavior; shutdown passed 10/10 zero-only.** The validation model reused Stop from the update thread, pidfd waited for server exit, and writer summary was required. The batch had 1279 final commands, all zero, maximum lease 149.276ms, no forced kill. Full regression 430 PASS, both ROS package builds/py_compile/diff-check PASS; the initial setup failure is retained.

The next PPO run FAILed before arm: watchdog 311.737ms; 314.861ms elapsed with no publish call, timer gap 323.198ms; the next publish took only 0.417ms. All 376 observed final commands were zero and pose/targets unchanged. SAC after failure is NOT RUN. No-arm diagnostics with native wait and `/proc` did not reproduce the delay; no runtime fix is proven. Historical 304.510ms/318.592ms/rclpy remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures, and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical and tied to their run/fingerprint; they do not supersede this update.
