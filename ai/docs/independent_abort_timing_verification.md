# B1b — independent abort measurement and validation

## Current results

The harness defect that finalized a snapshot before asynchronous E-stop was observed has been fixed. The independent client now prepares Gazebo Transport before authorization, confirms a read-only response, then receives a `CLOCK_MONOTONIC` deadline with boot ID. The client sends only one E-stop request, does not arm, creates no publisher and does not retry. A missing/incorrect/expired schedule after ready leads to E-stop and failure exit. This result is not yet considered completion of navigation or the Stage C benchmark.

Evidence is in `ai/evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/`. All measurements in this record share boot `52dd9e54-ea03-480f-b64d-38c797ce6fe3`; simulation time is stored separately. Watchdog **300 ms**, stop **0,85 s**, dwell **0,20 s simulation time** thresholds are unchanged. Motion limits **0,02 m/s** and **0,04 rad/s** are unchanged.

## Identified cause and limits

Run `timeout_03` remains **FAIL**. The fixed wall-time wait loop ended before the pose list contained an `emergency_stop` sample, causing `min()` to receive an empty set. This is an evidence collection ordering defect. Offline replay only proves that the stale-command branch stopped within 0,366 s; it does not prove that run's fallback. Old logs or FAIL labels were not changed.

The old run's 918,939 ms delay from the planned abort instant to the plugin callback could not be decomposed because client-side timestamps were missing. The new fixture measures request false while the robot is stationary:

| New client | Client call to plugin entry | Plugin handler | Plugin return to client return | Total |
|---|---:|---:|---:|---:|
| `gz service` CLI | 302,478 ms | 0,052 ms | 101,589 ms | 404,120 ms |
| Python native, process without subscription | 102,557 ms | 0,057 ms | 101,106 ms | 203,720 ms |

Raw: `zero_probe_01/stop_probe_{cli,native}.jsonl`, `watchdog.jsonl`; comparison: `readonly_latency_alignment.json`. CLI timestamps wrap process startup; they are not yet timestamps of transport byte transmission. False requests use separate sequential windows, each with exactly one callback; no shared ID is invented in Boolean or Twist messages. These numbers support preparing the client before the deadline; **they do not prove the complete cause of the old delay**.

## Validation on the current version

| Run | Result | Gazebo / odometry stop | Additional evidence |
|---|---|---:|---|
| `zero_probe_01` | PASS, all zero | No motion | Owner/epoch/arm/stop; max lease age 142,324 ms |
| `zero_scheduled_abort_01` | PASS, all zero | Not a moving-stop | Native request 2,233 ms; deadline to pose E-stop 14,133 ms; full dwell observed |
| `moving_stop_01` | PASS | 16,161 / 18,940 ms | Combined arc with motion; active 0,789108 s; max lease age 125,838 ms |
| `timeout_04`, SAC SIGSTOP | PASS probe and trace audit | 138,507 / 204,346 ms | Supervisor `stale_command`; fallback after fault 565,888 ms; max lease age 131,256 ms |
| `sensor_loss_01`, PPO SIGSTOP LiDAR bridge | PASS probe and trace audit | 248,539 / 329,282 ms | Supervisor `stale_feedback`; fallback after fault 572,194 ms; max lease age 116,794 ms |

Both SAC and PPO have nonzero candidates, nonzero final commands and measured displacement before the fault. Goal distances respectively 0,800000 → 0,799519 m and 0,800000 → 0,799040 m. **The goal was not reached**; navigation success is not inferred from this motion. After the fault, the supervisor stops before fallback. Suspended processes are resumed only after E-stop has latched; recovered data/candidates do not cause automatic arm or resumed motion. SAC recovery dwell: Gazebo 0,226 s, odometry 0,200 s, drift/velocity zero. PPO details are in the corresponding run's `fault_recovery_window.json`.

The record stores client request call/return, plugin entry/return, epoch, source fingerprint, checkpoint hash, ROS final commands, clock, odometry, pose and lifecycle. E-stop Boolean carries no event ID: the client ID is only a local correlation ID; the plugin callback is associated through a sequential service window, on the same verified boot/PID. Twist messages are not joined by payload.

## Preserved validation tool errors

The old `validate_fault_dwell_fix.py` file contained validator generation code instead of the validator. When called after `timeout_04`, it refused to overwrite itself, exit 1. The Gazebo probe had exited 0 and had complete raw evidence. The validator failure is preserved in `timeout_04/validator.log` and `validator_attempt_01.result.json`. The new validator `validate_scheduled_fault.py` rechecks that same trace without rerunning motion: exit 0, stdout and command in `validator_attempt_02.*`. The original wrapper is not called PASS and the tool error is not deleted.

The old report file also contained writer code; its original bytes/hash were saved in `previous_report_bytes.txt` and `report_repair.json`, then the existing report text from the completion review was restored. Repairing the report did not change experimental labels or data.

## Regression

**412 pytest PASS**, one Matplotlib Axes3D warning unrelated to the control path; two ROS packages build PASS; `py_compile` and `git diff --check` PASS. No new dependency was installed. Interpreter `/usr/bin/python3` reuses existing venv site-packages, with ROS/vendor paths. Commands, exit codes and stdout/stderr are in `regression/*result.json`, `pytest.xml` and `colcon_log/`.

## Gate and risks

The initial `zero_qualification/` sequence ended **7 PASS / 1 FAIL / 2 NOT RUN**. The runner calculated domains 226..235; session 8 used domain **233** and Fast DDS rejected it because the port exceeded the limit. The error occurred during ROS initialization, before the supervisor publisher, robot spawn and arm; the batch stopped. Actual error logs and `failure_classification.json` are preserved. This is an identified runner error, not a watchdog expiration.

The corrected runner uses domains **84..93**, checking the 0..101 range before launch. The new sequence is stored in `zero_qualification_domain_checked/`, rerun from the beginning with separate partitions and outputs. The old 7 PASS results are not accumulated, nor is old run 08 called PASS. Only completed outcomes are used for decisions.

Historical watchdog **304,510 ms**, publish **318,592 ms**, and subscription RuntimeError failures remain **UNRESOLVED**; the cause of each historical log is not attributed to the new fixture. The snapshot defect has been demonstrated; the old abort path launched the CLI after the deadline and client/discovery cost was measured separately in the new fixture. The component causing the entire old run's 918,939 ms delay remains unidentified. Timeout/stop thresholds were not increased, nor QoS or executor changed.

Goal completion, Stage C benchmark and collision-contact assessment are **NOT RUN in this cycle**. Gate B1b can only be closed within the validated smoke/fault scope; these results are insufficient to accept goal navigation or all of Stage C.

## Completed qualification results

**PASS 10/10** in zero_qualification_domain_checked/, harness source fingerprint 39fef3bf0112b4a2967c17e16de688af3772f0f724d160d1d644f923a553e65f. All sessions have domains 84..93, separate partition/GID/process, one explicit arm, current epoch, fresh watchdog status and zero-only. Total 1.149 final zero commands. Max lease age 165,674 ms; max deadline-to-pose-E-stop 33,636 ms. No watchdog expiration, simulator stall or nonzero wheel target. Trace writer completed, no drops; process cleanup without SIGKILL. Independent raw audit exit 0: current_evidence_audit.json, script finalize_current_audit.py --qualification zero_qualification_domain_checked.

The technical gate for bounded fixture smoke/fault and recovery is now PASS. The 7 prefix runs from the domain-error batch are not considered members of this sequence. Old FAIL results are preserved. Tests not performed on the full navigation configuration and the Stage C benchmark remain NOT RUN in this cycle. No commit/push/merge was created; exact Git status is saved with this record.

Git at finalization: branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, main remains `063012aa6fc618045ee6b0875ef1aaf56db14306`. **19 tracked unstaged, 212 untracked entries according to default porcelain, 0 staged**; 17.474 untracked files when fully enumerated. Tracked diff: 19 files, 2.841 insertions, 192 deletions, including all preexisting dirty work. Full list: `git_status.txt`, figures in `git_status_summary.json`; the tracked patch and current source snapshot are retained in the same evidence directory. The core file and previous evidence are preserved.
