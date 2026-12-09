# Run_01 finalization review using existing data

## Conclusion

Run_01 remains BLOCKED because there is no evidence of watchdog trace finalization or Gazebo exit status. The review only reads source and raw logs, does not run new ROS/Gazebo sessions and does not rerun qualification. Copies of the original logs are added to ai/evidence/prearm_qualification/original_logs with SHA-256. Original data is not modified.

## Additional evidence found

The original ROS log /home/nvviet05/.ros/log/2026-12-05-14-32-15-080912-LAP-17-464/launch.log and supervisor file python3_661_1796481140224.log were checked. The original ROS launch log records Gazebo PID 515, bridge 517/519, and supervisor matching evidence PID 661. It records SIGINT and clean exits for the bridge/state-publisher. There is no Gazebo process finished cleanly, exit status or watchdog_trace_summary.

The original Gazebo log /home/nvviet05/.gz/sim/log/2026-12-05T14:32:15.477987959/server_console.log records signal[2] at 14:32:33.5618 and SensorsPrivate::Stop at 14:32:33.5623. There is no subsequent record of shutdown completion. The SensorsPrivate::Stop marker indicates that the stop path began; it is insufficient to conclude that the renderer hung. Not every line of the plugin's std::cerr is recorded by the Gazebo Console logger, so this file does not imply that the summary was never emitted. No completion summary was found in the original artifacts from this attempt that were checked.

## Confirmed shutdown timeline and mechanism

Arm trace at monotonic 12425,755752778 s. Stop trigger 12426,763509390 s, receipt 12426,764843 s, ack 12426,765911307 s. The supervisor timer records downstream_stop at 12426,802491493 s. In the source, CommandSafetySupervisor.downstream_stop calls _disarm. The last publish-return is at 12431,630027802 s; supervisor_shutdown trace at 12431,696331788 s. Watchdog emergency_stop/zero status continues to be recorded until 12432,518052 s. Monotonic timestamps are separate from ROS/Gazebo log UTC; do not directly subtract the two clock domains to infer elapsed time.

verify_gazebo_command_path.process registers stop(child) with ExitStack. stop sends SIGINT to the process group, child.wait(timeout=7), and on TimeoutExpired sends SIGKILL to the same group and wait(timeout=3). The function does not record signal events, wait outcomes, child.returncode or escalation. Therefore harness exit 0 can pass through successful cleanup at the Python level after forced termination. The return code of the timeout/launch wrapper is also not necessarily the exit code of the child Gazebo server. There is no raw event to determine whether SIGKILL was actually used in run_01.

The plugin destructor calls StopTrace. StopTrace marks trace_stopping, wakes the writer, joins the thread, then writes watchdog_trace_summary to stderr. The writer swaps the queue, writes the batch, flushes, then finishes. The summary only proves that this section completed when it is actually written. There is no independent completion marker/file in run_01. Python trace_close only enqueues a sentinel; the writer is a daemon, with no join/completion receipt. The supervisor_shutdown event shows that the trace body reached that point; it does not confirm that all logger types finished flushing.

## Review validator

Validator v1 adds a missing_command condition immediately after arm. Source safety waits for a sample received after armed_at and holds zero on stale_feedback. V2 corrects the warm-up classification according to max_sample_age 300 ms, then requires continuous missing_command. Inspection confirmed that _feedback_fault returns STALE_FEEDBACK before the candidate/action handling branch, so that state returns zero and does not let nonzero through. V2 is reasonable for the current source mechanism, but the change was made after observing run_01 and must therefore be reviewed/frozen as a criterion for a new qualification. It is not used to change run_01 to PASS. Both validators retain the original outcomes, and v2 still does not pass completeness.

## Minimum corrections needed to verify the next attempt

1. The harness needs append-only records for each PID/PGID/start time, signal sent, monotonic timestamp, timeout, wait return and returncode, including forced termination.
2. Evidence of completed watchdog writer drain/flush and sequence/dropped counts must be persisted into artifacts belonging to the run. If completion does not occur, the validator must report BLOCKED/FAIL, without inferring completion from process disappearance.
3. The exit status or supervisor launch event for the Gazebo server must be collected separately with the stop/disarm/finalize/exit order. Do not increase the timeout merely to obtain PASS without knowing the shutdown contract.
4. Python daemon writer tails/counters need checking to avoid treating sentinel enqueue as completion.
5. Review the initial warm-up rule before freezing the new qualification.

These are proposed source corrections, not applied in this review. No runtime or shutdown root cause is proven solely from missing logs. Threshold 300 ms and stop 0,85 s are not involved in correcting log collection. A new qualification requires the final configuration/validator to be frozen; the current sequence has stopped and does not continue to run_02.

## Status

Owner/armed-window/zero/stop in raw evidence PASS. Evidence shutdown completeness BLOCKED. Historical 304,510 and 318,592 ms UNRESOLVED. 157 pytest, two ROS builds, syntax/diff checks from the end of the qualification cycle are the current results because the review does not change source. Exact Git status at ai/evidence/prearm_qualification/git-status.txt, branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. No commit/push/merge.


## New attempt after evidence-finalization instrumentation

See evidence_finalization_verification.md and ai/evidence/prearm_qualification_finalized. Separate finalization fixture PASS; the new attempt frozen before execution has run_01 PASS, run_02 FAIL acceptance/lifecycle, run_03–10 NOT RUN. Run_02 armed zero-only once, lease max 140,857 ms, 438 zero publish calls/returns, no expiry recorded; however, the launch wrapper exited 2 and Gazebo remained alive, missing the watchdog summary. The sequence stopped, with no retry. Gate 1 BLOCKED, no 10/10 PASS yet.

Original launch/server logs and process identities were saved, and only the Gazebo orphan from run_02 was cleaned up. The helper fault of waiting only for the leader was confirmed and corrected offline to wait for the entire active group; forced termination remains FAIL for the clean-exit contract. Test of a child process surviving the parent's exit PASS. Current regression 161 pytest PASS, two ROS builds, py_compile/diff check PASS; ai/evidence/cleanup_group_recovery contains commands and exit. Integration has not been rerun after this correction; run_02 is not relabeled and the old attempt is not combined. Historical 304,510/318,592 ms remain UNRESOLVED; the cause of Gazebo shutdown is undetermined. No commit, push/merge or motion.
