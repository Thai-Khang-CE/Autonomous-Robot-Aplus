# Verification of shutdown owner and RSP native signals

## Current conclusion

**The harness fix eliminates the duplicate SIGINT delivery path: PASS in unit tests, a native RSP fixture and one strict zero-only integration. Gate 1 has not been opened; 10/10 qualification has not been performed on this fix.** No cause is retrospectively assigned to historical RSP exit -2, Gazebo hang/code 2, watchdog age 304,510 ms or publish latency 318,592 ms; all remain UNRESOLVED.

This continues Stage B1b. The user requested continued work and discussion with ChatGPT. The review through Chrome gave conditional technical approval: verify the shutdown target, retain independent GNU timeout, test negative identity, native signal delivery and then one zero-only integration. No changes to the robot command path, supervisor logic, 300 ms watchdog, 0,85 s stop acceptance, acceleration limits, checkpoint or Overleaf.

## Tool recovery with reuse-first

strace/gdb were not found in PATH or audit_sandbox; sudo -n requires a password. apt-get download strace=6.8-0ubuntu2 and dpkg-deb -x were used under /home/nvviet05/robot_aplus_ws/audit_sandbox/diagnostic_tools/strace. No system package was installed, no root access was requested and ptrace_scope=1 was not changed. The binary and .deb are outside the repo; hashes and the exact method are in ai/evidence/rsp_signal_diagnosis/tool_recovery.json, tool_download.log.

User-level strace --daemonize=session -f observes the tracee from exec, with the tracer in a different SID/PGID from the group receiving SIGINT. The positive control verifies a known sender PID, custom handler and restoration of SIG_DFL, two SIGINT deliveries then exit -2. Native PIDs in the trace match actual process PIDs from /proc/runtime; CLONE_THREAD additionally maps TIDs belonging to RSP. These IDs are not used to match another kernel/ftrace namespace or processes from another session.

Strace -ttt records separate epoch/realtime timestamps. CLOCK_MONOTONIC in harness/launch is used for elapsed lifecycle. Strace realtime is not subtracted from monotonic to calculate latency. The initial control/baseline had a --kill-on-exit guard but it did not trigger; the proof after the fix omits this flag. No syscall/delay injection. Ptrace changes scheduling; traced runs are not a performance baseline or stop-latency acceptance.

## Native RSP before the fix

The actual robot_state_publisher fixture only publishes TF, with a minimal URDF containing one base_link, ROS LOCALHOST domains 154/155; no Gazebo, supervisor, arm or velocity publishers. It uses the same GNU timeout -k 6s -s INT 90s and public launch start/shutdown/exit events.

| Case | SIGINT delivery to RSP/TID | Exit |
|---|---|---:|
| Send to CLI leader 443 only | RSP 458 receives once from CLI 443 | 0 |
| Send to group 474 | RSP 496/TID 500 receives from harness 422, timeout 474 and CLI 490 | 0 |

Native logs record rt_sigaction registrations of a custom SIGINT handler followed by restoration of SIG_DFL during teardown; in the group case all three deliveries precede restoration in this session. Exit -2 was not reproduced. Three delivery paths for one harness stop request were demonstrated; it has not been proven that the three deliveries caused the historical failure.

Raw: rsp_leader/native.log, rsp_group/native.log, processes_before.json, launch_events.jsonl and signal_analysis.json. Lifecycle completed, the group was empty and the tracer exited in both fixtures.

## Small harness correction

verify_gazebo_command_path.process accepts optional shutdown_command. Current launch calls in verify_policy_navigation.py and the zero-command probe declare the expected ROS CLI. The _signal_shutdown function sends graceful SIGINT only when exactly one direct child of the created wrapper is found:

- Boot ID and wrapper start_ticks still match.
- PPID, PGID/SID, liveness and command prefix are correct within the probe's separate group.
- /proc/PID/exe matches the expected executable or script interpreter.
- Open pidfd and reread identity/command before pidfd_send_signal; changed start time, parent, session or executable causes rejection.

Graceful SIGINT is sent only to the verified ROS Launch CLI. The CLI handles forwarding to children. GNU timeout receives no stop signal from the harness and retains its deadline and independent group-kill fallback. No --foreground is used and deadline/kill-after are unchanged. If the owner cannot be verified or is ambiguous, shutdown_owner_unverified is recorded, with no signal sent to a guessed PID; the existing 7 s grace and group SIGKILL fallback still explicitly record forced FAIL.

Subprocesses that do not opt into shutdown_command retain their old behavior for compatibility. Other moving/reset harnesses were not migrated to opt-in in this iteration; they are not considered verified with the new protocol. The source change belongs to the harness, not rclpy/rclcpp, the bridge or watchdog/controller.

## Unit tests, native proof and independent fallback

11 targeted finalization/identity tests PASS, including graceful forwarding, forced cleanup, leader exit while a child remains alive, unknown/ambiguous owner rejection and fault injection for wrong boot/parent/session/start_time. When identity is invalid, pidfd_send_signal is not called. Raw shutdown_identity_tests.log/exit.

Final native proof on source with exe/start_ticks checks (rsp_verified_owner): harness 468 sends SIGINT to CLI 487; RSP 502 receives exactly one SIGINT from 487; timeout 482 receives no SIGINT. RSP/CLI/wrapper exit 0, the group is empty and the tracer exits. rt_sigaction/disposition, wait4/waitid/sigprocmask were captured. No latency baseline was measured under ptrace.

The timeout_fallback fault fixture does not call the stop helper: GNU timeout sends SIGINT itself, then after kill-after 6 s calls kill(0,SIGKILL), ends -9 and leaves the group empty. Total time 7,023 s with a 1 s deadline applies only to the fault fixture; the production preflight deadline 90 s and kill-after 6 s are unchanged. This is expected destructive shutdown of dummy processes, not a Gazebo clean-exit PASS.

## One zero-only integration on the real configuration

Nominal simulation.launch.py, world motion_safety_fixture, gui=false/headless-rendering, the existing isolated scan bridge and diagnostic command bridge overlay were retained. No strace/public-event wrapper was used in integration to avoid ptrace overhead. One explicit arm, zero-only window 1 s, correlated stop. No PPO/SAC workers or candidate commands.

The first zero_preflight invocation exited 1 at the configuration guard because the preparation script set the wrong GZ_PARTITION prefix. No ROS node or Gazebo was created; only the resource sampler was started and cleaned up. This was a Codex script configuration error, not a runtime safety failure. Raw FAIL and manifest are preserved. The prefix was corrected to robot_aplus_qualification_ without changing the source guard; the configured script/manifest were saved separately. This was not a runtime failure retry and criteria were not changed.

The actual execution was in zero_preflight_configured, domain 159, partition robot_aplus_qualification_shutdown_owner_zero_preflight_configured. Source/binary/config/validator hashes were frozen before the run and unchanged on recheck afterward. Harness exit 0 and independent strict validator exit 0. The validator was copied from the previously frozen contract, adding only a requirement for one verified shutdown_owner receipt and prohibiting shutdown_owner_unverified, without relaxing clean exit/drop count criteria.

| Observation | Result |
|---|---:|
| Supervisor PID / start_ticks | 661 / 2004181 |
| Owner GID | 010ffb469502ced50000000000001a03 |
| Stable metadata | 100,730 ms |
| Source watchdog status age at arm | 18,596 ms |
| Epoch | 0 |
| Explicit arm | Once, accepted |
| Zero-only observation | 1,001914 s |
| Max receive/lease age | 128,815 ms < 300 ms |
| Watchdog expiration before stop | None recorded |
| Bridge callback / watchdog receive | 425 / 121 |
| Final nonzero commands | 0 |
| Correlated stop | PASS |
| Python/watchdog summaries | Completed/joined, dropped=0 |
| Gazebo and child processes | Clean exit, no process has died |
| Wrapper and group cleanup | Exit 0, empty group, no forced kill |
| Validator | PASS |

The zero-only result is not used to claim moving-stop or goal navigation success. One integration PASS does not replace 10/10 qualification. The old config FAIL, failed qualification and historical traces are all preserved.

## Regression and Git status

Current code: 168 pytest PASS (one matplotlib warning), robot_aplus_description and robot_aplus_simulation build PASS; py_compile and git diff --check exit 0. Exact commands/logs: regression.sh, regression.exit, pytest.log, colcon.log in ai/evidence/rsp_signal_diagnosis. Input hashes and binary hashes: zero_integration_inputs_configured.json; recheck PASS in zero_integration_input_check.json.

- PASS: verification of native sender/disposition in new sessions; elimination of redundant graceful delivery; negative identity tests and independent fallback; strict zero-only integration; regression.
- Preserved FAIL: first configuration guard invocation; all historical failures and strict child clean-exit from pre-fix probe 02.
- BLOCKED for motion: Gate 1 until review and qualification/current reset/re-arm/moving-stop prerequisites as needed.
- NOT RUN: 10-run qualification on the fix, current reset/re-arm, moving-stop or PPO/SAC motion, training/benchmark.

HEAD remains 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158, branch feat/gazebo-policy-adapter; the working tree has uncommitted source/evidence. No push/merge/main/Overleaf/historical checkpoint changes. Exact status and diff were saved with evidence before ending review. The accepted objective of the fix is elimination of measured redundant shutdown delivery, not historical root-cause resolution.
