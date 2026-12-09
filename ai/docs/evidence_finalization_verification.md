# Finalization verification and new zero-only qualification

## Current decision

**Gate 1 BLOCKED.** The new attempt has run_01 PASS, run_02 acceptance/lifecycle FAIL and run_03–10 NOT RUN. It stopped immediately at failure, without retry or motion. Separate attempts or fixtures are not combined to create 10/10 PASS.

This report continues Stage B1b without creating a new stage. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. Watchdog 300 ms and emergency-stop 0,85 s thresholds are unchanged. Observing zero is not a moving-stop test.

## Evidence finalization fix before the new attempt

After preserving the old attempt in ai/evidence/prearm_qualification, subprocess signal/wait/group membership receipts were added to verify_gazebo_command_path.py, drain/join and summaries to Python command_trace, and a summary to the C++ watchdog when its destructor completes. No changes to command interface, QoS, supervisor control semantics or watchdog limits.

Independent fixture ai/evidence/evidence_finalization/strict PASS with max lease age 133,855 ms, one explicit arm, zero-only window 1,003378 s, correlated stop, Python/watchdog summaries dropped=0, Gazebo clean exit and no remaining processes in the group. This is a separate instrumentation verification, not one of the 10 qualification runs.

Three offline tests and full regression before qualification: 160 pytest PASS, two package builds PASS, py_compile/diff check PASS. Commands and exits are in ai/evidence/evidence_finalization/regression.exit and ai/evidence/prearm_qualification_finalized/regression.sh. Whole-pipeline tracing overhead has no controlled comparison benchmark; expanded tracing is the fixed configuration tested, with no generalization to other configurations.

## Fixed attempt and results

Evidence: ai/evidence/prearm_qualification_finalized. Manifest SHA-256 e7903685f302a494e0392f056960a7f93f819fccde5b20b57bd63e52b78bd1a5. Source, tracked diff identity, binaries, configs, scripts and validator were frozen before run_01; the freeze was verified before each executed run. Each run uses a separate ROS domain and Gazebo partition. The validator was not changed between the two runs. The offline cleanup correction after FAIL is stored separately and is outside the executed manifest.

| Item | run_01 | run_02 |
|---|---:|---:|
| Harness exit | 0 | 0 |
| Acceptance | PASS | FAIL lifecycle/evidence |
| Supervisor PID | 677 | 1015 |
| Current epoch at arm | 0 | 0 |
| Explicit arm count | 1 | 1 |
| Watchdog source age at trace arm | 9,275 ms | 17,707 ms |
| Zero-only observation | 1,004538 s | 1,010023 s |
| Max lease age in receive trace | 114,420 ms | 140,857 ms |
| Watchdog receive count | 147 | 120 |
| Recorded watchdog expiration | 0 | 0 |
| Gazebo clean exit | Yes | Unverified; process remains alive |
| Watchdog summary dropped=0 | Present | Missing |
| Final nonzero commands | 0 | 0 |

Run_01 owner metadata was stable for 102,784 ms, GID 010ffb46a5029f910000000000001a03. Run_02 has 438 publish calls and 438 publish returns, all zero. Exact Twist matching across processes is not inferred. Run_02 raw watchdog sequence is continuous 1–242, 120 receives; source-status/owner/arm/zero/stop assertions before the lifecycle gate all passed. The tail summary is insufficient to guarantee absolutely complete logs afterward. Run_02 is not called an in-arm watchdog timeout.

## Run_02 timeline and confirmed defect

Same WSL boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf, CLOCK_MONOTONIC. Epoch and simulation time are recorded separately in raw traces.

| Event | Monotonic seconds |
|---|---:|
| Supervisor arm transition accepted | 14135,087466036 |
| Observation start | 14135,089187671 |
| Observation end | 14136,099210922 |
| Stop trigger preflight-796 | 14136,099854957 |
| Downstream stop receipt | 14136,102565000 |
| Stop acknowledgment | 14136,103859771 |
| SIGINT sent to group 816 | 14141,392228380 |
| Wrapper wait returned code 2 | 14141,462668468 |
| Receipt still has members 869/870/871/873 | 14141,473015542 |

Launch wrapper PID 816 runs timeout, ROS launch PID 817, Gazebo PID 869 start_ticks 1412674. Original Gazebo server_console records signal 2 followed by SensorsPrivate::Stop. There is no stack proving why Gazebo did not terminate; deadlock, duplicate signals or timeout propagation are not asserted as the cause.

Post-failure /proc inspection confirmed that the correct Gazebo PID/start time was still alive, with parent changed to WSL init. Original launch/server logs, process status/thread wchan were saved, and only this run's own processes were stopped. Additional SIGINT for 3 s and SIGTERM for 3 s were insufficient, requiring SIGKILL; the final state was recorded as Z. Forced termination is not called a clean exit. Raw FAIL was not modified. See run_02_review/orphan_cleanup.json, orphan_threads.json, post_failure_processes.json and log copies.

**Confirmed harness defect:** stop(child) waited only for the session leader; when the leader exited early, the helper recorded cleanup_complete while children were still alive. The new receipts make this defect observable. This is a detection/cleanup defect; it does not yet establish the cause holding Gazebo shutdown or launch code 2.

## Offline correction after FAIL

verify_gazebo_command_path.stop now waits for all active members in the process group within the existing 7 s grace period, instead of waiting only for the leader. If live members remain, it sends SIGKILL to the exact group created by the probe, records wait_timeout/signal, and fully records members and active_members at completion. Zombies are still recorded, not considered active execution. Forced shutdown continues to be rejected by the validator. The frozen qualification was not changed and Gazebo was not rerun.

New test test_parent_exit_does_not_hide_a_surviving_group_member creates a parent that exits 0 on SIGINT and a child that intentionally ignores SIGINT. The test verifies that the child is still seen at timeout and forcibly stopped; the parent's returncode 0 does not hide the failure. Four offline finalization tests PASS, new full regression 161 pytest PASS (one matplotlib warning), two ROS packages build PASS, py_compile and diff check exit 0. Exact commands/versions/exits: ai/evidence/cleanup_group_recovery/regression.sh, regression.exit, pytest.log, colcon.log, environment.json, packages.txt and gazebo_packages_actual.txt. Gazebo is installed through ros-jazzy-gz-sim-vendor; there is no package named gz-sim8; unmatched lookups are preserved, with no reinstallation.

## PASS / FAIL / BLOCKED / NOT RUN

- PASS: instrumentation finalization fixture, complete run_01, zero values observed in both runs, offline process-group correction, regression 161 tests and two builds.
- FAIL: run_02 acceptance; launch code 2, Gazebo orphan, missing watchdog finalization summary. FAIL is not relabeled PASS after the offline fix.
- BLOCKED: 10/10 qualification, Gate 1 and the proposal to open motion. Gazebo shutdown root cause and historical runtime latency remain unidentified.
- NOT RUN: run_03–10, integration rerun after cleanup correction, reset/re-arm on current code after gate failure, moving-stop and PPO/SAC motion/training/benchmark.

No commit because whole integration acceptance has not passed. HEAD and branch remain unchanged; the working tree is preserved. Exact status/diff: ai/evidence/cleanup_group_recovery/git_status.txt, git_diff_stat.txt and git_diff.txt. No push/merge/main/Overleaf/checkpoint changes.

The next step before any new qualification is to review the lifecycle failure and inspect signal/launch termination using an offline dummy fixture or stack evidence if work continues; do not independently reopen the 10-run sequence or switch to policy motion. Fixing process-group cleanup does not by itself prove that Gazebo shut down cleanly or that the historical fault is resolved.
