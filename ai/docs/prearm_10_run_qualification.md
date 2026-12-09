# Zero-only pre-arm qualification

## Results

The sequence stopped at run_01 because evidence cleanup was incomplete. The harness reported PASS and exit 0, but independent acceptance was BLOCKED. Runs 2-10 were NOT RUN. There was no 10/10 qualification PASS.

The user authorized continuing the work after discussion in Chrome. The qualification used the current nominal configuration, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, the verified diagnostic bridge overlay, and the existing limits. No PPO/SAC, training, or moving-stop test was run.

## Configuration frozen before the run

Each run had its own domain 111-120, partition robot_aplus_qualification_prearm_run_NN, and output directory. Initial manifest SHA-256 eeff455fec5f3f9c1057c2d345721e4566bf3fbd9af4c6fb181ab0ad6904f93b records HEAD, tracked diff hash, source/test/config hashes, and installed watchdog/bridge binary hashes. qualification.json records the criteria before run_01. Files are in ai/evidence/prearm_qualification.

The owner had to match the native GID, PID/boot/start time, with known metadata stable for 100 ms; the 3 s discovery deadline did not reset on metadata updates. Identity was rechecked before arming and throughout the observation window. Watchdog status source age had to be at most 300 ms; clock had to be valid/current epoch; sensors/TF had to be valid at arm. Exactly one explicit arm was allowed, with no candidate publication. The post-arm zero-only window was 1,0 s. Correlated stop and complete trace/lifecycle evidence were required. External timeout 85 s. Stop the sequence on the first runtime or validation error.

Script verify_policy_navigation.py adds option --zero-arm-observation-seconds, used only with --verify-zero-arm in the preflight phase. Supervisor/bridge/watchdog semantics were not changed for this qualification. The value is bounded to [0,2] s and fixed at 1,0 s for the sequence. Full source is preserved in before.patch and reviewed.patch.

## run_01 data

| Observation | Result |
|---|---:|
| Harness process exit | 0, PASS |
| Owner metadata known and stable | 271,312 ms |
| Watchdog source age at arm trace | 11,696 ms |
| Explicit arm | accepted once, epoch 0 |
| Observation window | 1,000216 s |
| Maximum lease age | 140,924 ms |
| Watchdog expiration | 0 events in raw trace |
| Supervisor publish calls | 472, all zero |
| Observer final command rows | 69, all zero |
| Watchdog receive / refresh | 124 / 124, continuous local sequence |
| wheel_targets_zero=false | 0 |
| Correlated stop | preflight-442 |
| Cleanup trace summary dropped=0 | Missing |
| Gazebo clean-exit confirmation in launch.log | Missing |
| Acceptance | BLOCKED |

Stop trigger 12426,763509390 s, downstream receipt 12426,764843 s, ack 12426,765911307 s. The watchdog continued to report emergency_stop and wheel targets zero until 12432,518052 s. Zero-command publication is not used to infer moving-stop acceptance.

## Validator failure caused by an added test condition

Validator v1 required every timer after arming to report missing_command immediately. Source CommandSafetySupervisor._feedback_fault requires scans and odometry received after armed_at. Therefore, the first timers may keep zero output with stale_feedback while waiting for new samples. Raw run_01 recorded stale_feedback at 1,705 / 44,877 / 95,611 ms, then missing_command at 147,621 ms. The condition newly added by this qualification's v1 validator did not match the source contract.

validator_v1.py, outcomes_validator_v1.json, runs_validator_v1.csv, frozen_manifest_validator_v1.json, and validation_error.log were preserved. Validator v2 on the same raw data allows the initial sample-wait period within the existing max_sample_age of 300 ms, then requires a continuously healthy state. Integration run_01 was not repeated. Production source, timeout, world, run parameters, and thresholds were unchanged.

Validation v2 still FAILS because watchdog_trace_summary dropped=0 is missing. The source emits that summary only when plugin teardown calls StopTrace. launch.log also does not record Gazebo finished cleanly. Thus there is insufficient evidence to prove clean lifecycle completion or that no tail trace was lost. After abort, /proc review found no qualification processes, but it did not establish the Gazebo exit code. No destructor hang or cleanup cause is inferred from the missing log.

Version 2 is saved separately; review_manifest_validator_v2.json records that only the validator changed compared with the initial manifest. freeze_review.txt confirms all production source/binary/config hashes remained the same. The v1 FAIL was not relabeled PASS. Final run_01 acceptance remains BLOCKED because required evidence is missing; run_02-10 were not executed.

## Current regression and limitations

157 pytest PASS, one matplotlib warning, two ROS package builds PASS. py_compile and git diff --check exited 0. regression_final.exit, pytest_final.log, and colcon_final.log contain the current results. Exact command is in regression_after_review.sh; run_one.sh and batch.py retain the qualification commands. runs.csv records each run and NOT RUN for the remaining runs.

There is no comparative benchmark of full-pipeline tracing overhead. Tracing was fixed at expanded level, resource sampler at 100 ms, bridge mmap CPU/wall, and watchdog async. A healthy armed window is not treated as an explanation of historical latency. The historical 304,510 ms expiration and 318,592 ms publish remain UNRESOLVED.

The working tree is uncommitted. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. Exact Git status/diff is in the evidence. No push/merge/main/Overleaf/checkpoint edits.


## New attempt after evidence-finalization instrumentation

See evidence_finalization_verification.md and ai/evidence/prearm_qualification_finalized. The separate finalization fixture PASSed; the new pre-run frozen attempt had run_01 PASS, run_02 FAIL acceptance/lifecycle, and run_03-10 NOT RUN. Run_02 explicitly armed once in zero-only mode, with maximum lease 140,857 ms, 438 zero publish calls/returns, and no recorded expiry; however, the launch wrapper exited 2, Gazebo remained alive, and the watchdog summary was missing. The sequence stopped; no retry. Gate 1 BLOCKED; not 10/10 PASS.

Original launch/server logs and process identities were saved; the Gazebo orphan from run_02 was cleaned up separately. The helper's behavior of waiting only for the leader was confirmed and fixed offline to wait for the full active group; forced termination still fails the clean-exit contract. The test for a child process surviving its parent exit PASSed. Current regression: 161 pytest PASS, two ROS builds, py_compile/diff check PASS; commands and exit are in ai/evidence/cleanup_group_recovery. This fix was not rerun in integration; run_02 was not relabeled and attempts were not combined. Historical 304,510/318,592 ms remain UNRESOLVED; the cause of Gazebo shutdown is unknown. No commit, push/merge, or motion.

## Next qualification attempt: supervisor shutdown race

A separate qualification attempt, frozen manifest `f39d2d9368e1b80d65c73e9e7025d130abf293b6eac33b899997e1df37f0ab6f`, stopped at run_01 when the validator could not find `supervisor.jsonl.summary.json`. Harness exit 0 does not replace validation: the run is **FAIL**, not PASS. Runs `run_02`-`run_10` are **NOT RUN**; no retry and no combining other attempts.

The run explicitly armed in epoch 0 with source status age 10.885 ms, recorded 474 publish-call/return pairs, all zero values, maximum downstream lease/receive age 109.191 ms, and no watchdog-expiration event in the trace; correlated stop `preflight-459` was received and acknowledged downstream. Watchdog summary had 230 events, dropped=0, writer joined. However, Python supervisor exited 1 and its writer summary was missing, so the tail of the Python trace was not verified. These measurements do not make the run PASS.

The traceback at `ai/evidence/prearm_shutdown_owner_qualification/run_01/supervisor.log` confirms that SIGINT caused `KeyboardInterrupt` in `rclpy.spin`; in `finally`, `rclpy.ok()` still allowed execution to enter final `_publish(Velocity())`, but `count_publishers()` raised `RCLError: rcl node's context is invalid`. Input closure, node destruction, and trace-writer shutdown were skipped. This is a shutdown/evidence-completion error in the new run; it is not evidence of a watchdog timeout during the armed window and does not explain the historical 304.510 ms expiration or 318.592 ms publish interval.

A small fix was applied in `ros_command_supervisor.main`: handle `KeyboardInterrupt` separately; disarm/clear candidates and make no further ROS graph/publish calls during interrupted teardown; nested `finally` still attempts to close input, destroy the node, write/close the trace, then `try_shutdown`. The correlated stop had been acknowledged before teardown; the independent watchdog remains unchanged. Unexpected executor/runtime errors are not swallowed. The 7 new offline fault-injection tests and full suite **175 PASS**, two ROS package builds PASS, `py_compile`, and `git diff --check` PASS according to `run_01_review/current_regression`. This fix has not been run in ROS/Gazebo.

Because the attempt FAILed, do not rerun integration or the remaining runs in this sequence. A separate review is needed before opening another qualification attempt. Zero-only 10/10 qualification remains **BLOCKED**; PPO/SAC motion remains **NOT RUN / NOT AUTHORIZED**.

## New post-fix qualification attempt and stopping result

After the supervisor-cleanup fix, the independent corrected-prefix attempt used new manifest `8cd1c595220a646d93d438a1efbfdcf30e6a79f22a5b1fc9eb6726a406a84ae1` at `ai/evidence/postfix_shutdown_qualification_guarded`. An earlier invocation with a wrong partition prefix was rejected by the guard before ROS/Gazebo initialization and retained separately at `ai/evidence/postfix_shutdown_qualification`; it does not count as a runtime test.

Corrected-prefix run_01 executed strict zero-only preflight; source status/epoch, unique owner, arming, and the zero-only window passed validator conditions before the lifecycle gate. After the fix, the supervisor exited 0 with a complete trace summary: 1937 events, dropped=0. There were 472 publish call/returns, all zero. Watchdog trace had 114 receive/114 lease refresh; maximum age 124.050 ms, with no recorded expiration event. Stop `preflight-644` had downstream receipt and ack.

The run still **FAILed** because the Gazebo server did not shut down cleanly: launch sent SIGINT to the verified owner; ROS children exited 0, but gz-1 did not stop within 5 s and received SIGTERM; after a 7 s grace, the harness sent SIGKILL, and the launch wrapper returned code -9. The plugin summary did not appear and the strict validator rejected lifecycle completion. Runs run_02-run_10 were **NOT RUN**, stopping by the first-failure rule.

This confirms in integration that the supervisor cleanup fix handled the supervisor's own shutdown, but did not restore system-level acceptance. The cause of the Gazebo server shutdown hang remains unknown; timing/criteria were not changed and no speculative fix was made. Gate 1 remains BLOCKED.


## Independent attempt after parser fix and domain limit correction - 2026-12-06

Frozen manifest `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`; same source/binary/validator, domain IDs 221-230, stop-on-first-failure. Result **10/10 PASS**; every run explicitly armed/stopped, with a 1.000-1.0045 s zero-only window, all final Twist rows zero, trace summary/drop counters and launch cleanup PASS. Maximum watchdog lease age **146.845 ms**, maximum source status age **32.165 ms**, minimum owner-metadata stability **100.730 ms**. All 10 runs used the same WSL boot ID `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`; no stale process remained after a run. Raw per-run logs, CSV, lifecycle journals, outcomes, and scripts: `../evidence/prearm_zero_only_qualification_domain_correction_2026-12-06/`.

The immediately preceding attempt had run_03 FAIL before ROS initialization because ROS_DOMAIN_ID=233; that error is preserved and is not counted in the 10-run attempt above. The corrected attempt changed only domain allocation to a supported range; watchdog/stop limits and acceptance were unchanged. The SAC policy gate still FAILed after 10/10, so 10/10 certifies only zero-only pre-arm reliability.
