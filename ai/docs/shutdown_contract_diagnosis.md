# Offline shutdown contract diagnosis in Stage B1b

## Scope and decision

Continue reviewing the failure of attempt e7903685f302a494e0392f056960a7f93f819fccde5b20b57bd63e52b78bd1a5. No new project stage is created. No Gazebo, supervisor, robot, qualification or policy was run in these fixtures; only ROS launch with dummy Python processes. **Gate 1 remains BLOCKED.** The user authorized Gazebo motion after each gate PASS, but this gate has not passed.

The run_02 results were sent to the ChatGPT conversation open in Chrome under user authorization, and the review response was read. The review agreed with lifecycle/evidence FAIL classification and offline checks before any new qualification. This is technical consultation, not a replacement for evidence or the user's authorization decision.

## Preserved evidence

ai/evidence/prearm_qualification_finalized retains the frozen manifest, validator, run_01 PASS, run_02 FAIL and run_03–10 NOT RUN unchanged. Copies of original logs and /proc status/thread wchan are in run_02_review. Separate forced cleanup of PID 869/start_ticks 1412674 is recorded; no pkill or killing of processes outside the fixture was used. The final snapshot ai/evidence/cleanup_group_recovery/final_process_audit.json found no running process with the qualification partition.

ai/evidence/shutdown_contract contains dummy_child.py, dummy.launch.py, run.py, event JSONL, pre-shutdown PID/PGID, launch logs, lifecycle receipts and copied ROS Python source used for inspection. preservation_hashes.json retains raw checksums; neither runner nor raw evidence was modified after FAIL.

## Execution sequence and instrumentation points

The fixture uses the exact wrapper timeout -k 6s -s INT 90s ros2 launch <dummy.launch.py>, Popen(start_new_session=True), SIGINT to the process group. The dummy child installs SIGINT/SIGTERM handlers and appends and fsyncs each event. Each event has CLOCK_MONOTONIC ns, boot ID, PID, PPID, PGID; there are no ROS messages or commands.

Cases graceful/delayed/missing_summary use the fixed helper that waits for the group. Case legacy_graceful reproduces the old pattern of waiting for the leader first, then the new helper cleans up the fixture; additional signals from this cleanup are recorded separately. The legacy case is not used to infer the signal count of real run_02.

## Actual execution results

| Case | Wrapper exit | Dummy signals received | Summary | Fixture result |
|---|---:|---|---|---|
| legacy_graceful | 0 | SIGINT x3 | Present | PASS |
| group_graceful | 0 | SIGINT x2 | Present | PASS |
| group_delayed | 0 | SIGINT x2 | Present after delay 1 s | PASS |
| group_missing_summary | 0 | SIGINT x2 | Intentionally omitted | PASS for missing-summary test; insufficient for qualification |
| group_ignores_signals | -9 | SIGINT x2, SIGTERM | Absent | Runner FAIL due to assertion about escalation source |

The fifth case had no active member at the final receipt. ROS launch records SIGTERM escalation after 5 s. Wrapper wait returns -9 and the whole group disappears 6,030336188 s after SIGINT. This is consistent with timeout -k 6s; there is no kernel signal-sender trace to establish who sent SIGKILL. The helper had not reached its 7 s deadline, so it did not record SIGKILL itself. The runner assertion requiring the helper itself to send SIGKILL is overly specific. exit.txt=1 and runner.log are preserved unchanged; ignored_signal_review.json is a separate analysis of raw evidence, does not turn runner FAIL into PASS and does not rerun the case.

The fixtures show that group SIGINT can travel through multiple forwarding paths and clean wrapper exit 0 does not guarantee a summary is present. Signal multiplicity is not inferred to be the cause of real run_02. The fixture has not reproduced wrapper exit 2.

## Provable exit-code interpretation

GNU timeout help states: 124 means timeout deadline, 125/126/127 are wrapper/command errors; other cases return the command's exit status, or 137 when killed. When the wrapper itself receives SIGKILL, subprocess.returncode can be -9. Code 2 in run_02 is not assigned to timeout, Gazebo crash or kill from the available data.

Copied local ROS source: ros2cli_source.py has except KeyboardInterrupt: rc = signal.SIGINT (value 2). launch_service_source.py catches KeyboardInterrupt in the run loop, while CancelledError and exceptions produce return_code=1. Thus code 2 has a valid path in ROS CLI through KeyboardInterrupt outside launch handling; this does not prove it was the actual run_02 path. No native/signal trace exists at the historical moment to establish it.

The actual Gazebo log stops at SensorsPrivate::Stop after signal 2. Later /proc inspection confirmed that the process was alive before forced cleanup, not merely a zombie snapshot immediately after parent wait. Thread wchan does not provide enough native call stacks to call this a deadlock. Why Gazebo failed to shut down and why launch exited 2 remain UNRESOLVED.

The watchdog summary is written in the destructor after StopTrace join. A process that does not reach finalization or receives SIGKILL may produce no summary; a missing summary does not by itself indicate a stuck writer join. Watchdog logic was not changed and the summary requirement was not removed to obtain PASS.

## Offline-verified correction

The previous helper only called child.wait(7), which can complete when the timeout/launch leader exits while Gazebo remains alive. The new helper waits for active members of the exact process group within the same 7 s grace, recording timeout and escalation if needed; zombies are recorded separately from active execution. A real fork test with a child ignoring SIGINT and parent exiting 0 verified that the helper continues waiting and kills the group instead of treating leader exit as successful cleanup. Forced signals or orphan/zombie evidence still fail the frozen qualification's clean-exit contract.

No changes to the 300 ms watchdog, 0,85 s stop criterion, owner identity, QoS or arm logic. No speculative signal-target redesign was applied. No integration rerun after the correction.

## Verification and limits

- PASS: 4/4 offline evidence-finalization tests, full current 161 pytest, two ROS builds, py_compile and diff check. Commands/exits in ai/evidence/cleanup_group_recovery.
- PASS: four dummy cases completed as expected; raw review of the abrupt-kill case distinguishes helper timeout from wrapper exit.
- FAIL: the original dummy runner assertion in the fifth case is preserved; frozen qualification run_02 remains lifecycle/evidence FAIL.
- BLOCKED: real shutdown root cause, Gate 1, 10/10 qualification requirement. Historical watchdog 304,510 ms and publish 318,592 ms remain UNRESOLVED.
- NOT RUN: further real preflight/qualification, current reset/re-arm, moving-stop and PPO/SAC motion, training/benchmark.

No commit because whole integration acceptance has not passed. HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158, branch feat/gazebo-policy-adapter. Exact current Git status/diff in ai/evidence/cleanup_group_recovery/git_status.txt, git_diff_stat.txt and git_diff.txt; all uncommitted work remains intact. End the focused review without opening a new qualification by continuing run_03 or modifying the old attempt's criteria.


## Final review through Chrome

The final offline results were sent and ChatGPT's response was read: the review agreed to close the focused review, retain run_01 PASS / run_02 FAIL / run_03–10 NOT RUN and Gate 1 BLOCKED. The cleanup fix only PASS at the offline level; it has not proven that Gazebo shutdown is fixed. There is no request to create a new stage or investigate another iteration. The user's conditional motion authorization applies only after mandatory gates PASS. The consultation response is not used to change raw evidence labels or open the gate.


## Runtime probe without commands after the request to continue

See shutdown_runtime_verification.md and ai/evidence/shutdown_runtime_diagnosis. Two probes without supervisor/arm/velocity publisher verify Gazebo/watchdog shutdown and group cleanup. Public launch events in probe 02 also record robot_state_publisher exit -2 after teardown. Harness summary PASS is insufficient for strict clean-exit acceptance: independent review records FAIL and stops further Gazebo runs. No pre-arm watchdog fault or nonzero commands. Gate 1 BLOCKED, new qualification and motion NOT RUN. 161 pytest, two ROS builds, py_compile and diff check PASS in the new iteration. Historical latency and Gazebo hang/code2 remain UNRESOLVED; no production code or historical evidence was modified in this iteration.
