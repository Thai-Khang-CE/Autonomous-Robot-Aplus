# Pre-arm qualification decision

**QUALIFICATION BLOCKED, Gate 1 has not opened.**

| Item | Result |
|---|---|
| Frozen nominal source/binary/config and one independent run | PASS |
| Owner GID/process/known metadata >=100 ms | PASS run_01 |
| Explicit arm, epoch 0, fresh source watchdog status | PASS run_01 |
| Zero-only observation for 1 s and correlated stop | PASS according to raw evidence |
| Watchdog timeout 300 ms | No expiry recorded |
| Full cleanup/drop-counter evidence | BLOCKED, missing watchdog summary and clean Gazebo exit |
| Validator v1 | FAIL due to an overly strict test oracle for the initial post-arm sample wait, record retained |
| Validator v2 reevaluating the same run | FAIL trace completeness |
| Qualification 10/10 | NOT ACHIEVED |
| Run_02–run_10 | NOT RUN after first blocker |
| New regression | PASS 157 pytest, two ROS builds, py_compile/diff check |
| Historical latency 304,510 / 318,592 ms | UNRESOLVED |
| Moving-stop 0,85 s, PPO/SAC, training/benchmark | NOT RUN |

Harness run exit 0 is insufficient for acceptance when lifecycle traces are missing. No retry, threshold increase or watchdog source change to seek PASS. Details in prearm_10_run_qualification.md and ai/evidence/prearm_qualification.

The next condition requiring review is shutdown/trace completion evidence for the current configuration. The root cause of the missing log portion has not been established. The post-arm validator fix is recorded separately in validator_correction.md; it does not open the gate or change the missing-evidence result. No commit was created because qualification has not been fully verified. Git status and tracked diff are saved in evidence with execution timestamps for each run.

## Original artifact review completed

The original ROS launch log and Gazebo server_console for the exact run do not provide the missing dropped summary or exit status. The Gazebo log stops at SensorsPrivate::Stop after SIGINT. stop(child) currently does not record wait/escalation results, so harness exit 0 has not confirmed clean Gazebo exit. Review run_01_evidence_finalization_review.md records the necessary minimum instrumentation correction, without applying source changes or running further simulation. Run_01 remains BLOCKED, run_02–10 NOT RUN.


## New attempt after evidence-finalization instrumentation

See evidence_finalization_verification.md and ai/evidence/prearm_qualification_finalized. The separate finalization fixture PASS; the new attempt frozen before execution has run_01 PASS, run_02 FAIL acceptance/lifecycle, run_03–10 NOT RUN. Run_02 armed zero-only once, lease max 140,857 ms, 438 zero publish calls/returns, no expiry recorded; however, the launch wrapper exited 2 and Gazebo remained alive, missing watchdog summary. Sequence stopped, no retry. Gate 1 BLOCKED, no 10/10 PASS yet.

Original launch/server logs and process identities were saved; only the Gazebo orphan from run_02 was cleaned up. The helper's leader-only wait error was confirmed and fixed offline to wait for the entire active group; forced termination still means FAIL for the clean-exit contract. The test for a child process surviving parent exit PASS. Current regression 161 pytest PASS, two ROS builds, py_compile/diff check PASS; ai/evidence/cleanup_group_recovery contains commands and exits. This fix has not been rerun in integration; run_02 was not relabelled and old attempts were not combined. Historical 304,510/318,592 ms remain UNRESOLVED; Gazebo shutdown cause unidentified. No commit, push/merge or motion.


## No-command runtime probes after the request to continue

See shutdown_runtime_verification.md and ai/evidence/shutdown_runtime_diagnosis. Two probes without supervisor/arm/velocity publisher verify Gazebo/watchdog shutdown and group cleanup. Public launch events in probe 02 also record robot_state_publisher exit -2 after teardown. Harness summary PASS is insufficient for strict clean-exit acceptance: independent review records FAIL and stops further Gazebo. No pre-arm watchdog fault or nonzero commands. Gate 1 BLOCKED, new qualification and motion NOT RUN. 161 pytest, two ROS builds, py_compile and diff check PASS in the new round. Historical latency and Gazebo hang/code2 remain UNRESOLVED; no production code or historical evidence edits in this round.


## Single shutdown owner fix verified

See shutdown_owner_verification.md and ai/evidence/rsp_signal_diagnosis. Native actual RSP proves that group SIGINT creates three delivery paths (harness, timeout, ROS CLI), while leader-only has one. The harness was fixed to use pidfd_send_signal to the verified CLI child, retaining GNU timeout/group fallback and all safety limits. 168 pytest, two ROS builds, native single-delivery proof and independent fallback PASS. One strict zero-only integration on the actual configuration PASS, maximum lease age at receive 128,815 ms; all commands zero, correlated stop, trace drop0 and all child clean exit. The initial prefix configuration error is retained separately, rejected before ROS/Gazebo; no runtime retry. Historical failures remain UNRESOLVED. No 10/10 qualification or motion on the fix yet at this review time.

## Update after shutdown-owner qualification attempt

The new qualification attempt stopped at `run_01` (**FAIL**): the validator did not find the supervisor trace summary after teardown raised `RCLError` because the ROS context became invalid between `rclpy.ok()` and the final `_publish()`. The run armed zero-only, stop had a correlated ack, watchdog recorded no expiry, but supervisor exit 1 and Python trace-tail completeness UNVERIFIED. `run_02`–`run_10` **NOT RUN**. This cannot count as qualification PASS.

Teardown was fixed and 7 offline fault tests added. Current regression: **175 pytest PASS**, two ROS builds PASS, py_compile/diff-check PASS. These are only post-fix offline tests; no ROS/Gazebo integration has run on the new source. Therefore Gate 1 remains **BLOCKED**, with no 10-run qualification or motion started. Historical 304.510 ms / 318.592 ms remain **UNRESOLVED**.

## Post-fix integration results

The supervisor cleanup patch passed one actual integration: supervisor exit 0, trace `completed=true`, 1937 events, dropped=0; correlated stop ack preceded teardown. Zero-only arm, 472/472 publishes all zero; watchdog 114 receive/114 refresh, max 124.050 ms and no expiration recorded.

The strict run still has lifecycle **FAIL**: the Gazebo server did not stop after SIGINT/SIGTERM; the harness terminated the process group with SIGKILL after the current grace period, launch returncode -9, watchdog plugin summary missing. `run_02`–`run_10` **NOT RUN**. No retry or relaxation of grace/limits. Gazebo shutdown failure remains unresolved; Gate 1 remains BLOCKED, motion is not permitted.


## Independent qualification after clock parser fix — 2026-12-06

Attempt `prearm_zero_only_qualification_domain_correction_2026-12-06` achieved **10/10 PASS** with manifest `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`. Each run used domain 221–230, current epoch 0, verified owner GID/PID/start-time, metadata stable for at least 100 ms, fresh watchdog source status, explicit arm, zero-only window ≥1.0 s, correlated stop, complete trace and clean shutdown. Highest lease age 146.845 ms (<300 ms); highest source status age 32.165 ms; final command rows in all 10 runs were zero. Raw details: `../evidence/prearm_zero_only_qualification_domain_correction_2026-12-06/`.

The preceding batch `prearm_zero_only_qualification_clock_parser_2026-12-06` correctly stopped at run_03 **FAIL** because the runner assigned ROS_DOMAIN_ID=233; CycloneDDS rejected a domain above the limit before supervisor creation/arm. Run_01/02 PASS and run_04–10 NOT RUN, not added to the new 10/10 attempt; original evidence retained at `../evidence/prearm_zero_only_qualification_clock_parser_2026-12-06/`.

This conclusion only passes the zero-only pre-arm gate; it does not prove that policy can control the robot. A new arc-stop test on the same source/binary PASS: 0.011651 s by Gazebo, 0.034245 s by odometry, below 0.85 s. But the following SAC 0.8 s **FAIL**: the worker generated 11 nonzero candidates, the supervisor published no nonzero final command, the robot did not move and the sequence had to stop. Stage B1b overall remains **BLOCKED**; no PPO or SAC retry. Historical 304.510 ms / 318.592 ms remain UNRESOLVED.
