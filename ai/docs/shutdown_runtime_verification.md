# Runtime shutdown verification with a no-velocity probe

## Stage B1b conclusion

**Gate 1 BLOCKED.** After the user asked to continue discussing and working, the probe design was discussed with ChatGPT in Chrome, and an offline bootstrap plus two separate lifecycle probes were run; these were not qualification or preflight runs. There was no supervisor, arming, candidate, or /cmd_vel publisher. No new stage was created.

There is evidence that Gazebo/watchdog and group cleanup completed in both probes. The second probe recorded all public launch events and also detected robot_state_publisher exiting with -2 after shutdown. Wrapper exit 0 did not satisfy the existing strict lifecycle criterion. Further Gazebo runs were stopped after this finding; no new qualification or motion was started.

Production source, binaries, QoS, watchdog, arming, and the ROS distribution were not changed in this run. The only new changes are diagnostic scripts/raw evidence and documentation. The 300 ms watchdog threshold and 0,85 s emergency-stop threshold are unchanged. The group-cleanup fix from the previous run was used as-is.

## Environment and preservation

Repository /home/nvviet05/robot_aplus_ws/repo, branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. All modified/untracked files, previous run_01 PASS, run_02 FAIL, run_03-10 NOT RUN, and manifest e7903685f302a494e0392f056960a7f93f819fccde5b20b57bd63e52b78bd1a5 were preserved. The failed attempt was not resumed.

Reused /usr/bin/python3 3.12.3, the existing audit_sandbox dependency environment, /opt/ros/jazzy/setup.bash, install/setup.bash, and bridge_diagnostic/install/local_setup.bash. No environment was installed or recreated. WSL boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf is recorded in the Python, helper, and launch-event traces. CLOCK_MONOTONIC ns is used for elapsed lifecycle timing; ROS simulation stamps are kept separately in clock.json and scan_timing.json. Latency is not calculated across different clock domains.

GDB and strace are not in PATH; native Gazebo stacks were not captured. No new tools were installed for this probe, and no native deadlock is inferred from wchan or the last log line. There is no CodeGraph index in the repository.

## Bootstrap and observability

Diagnostic ros_entry_trace.py runs the installed ROS executable using runpy, preserves argv, and re-raises every exit/exception. Help smoke test exit 0; actual dummy-launch signal fixture PASS. Comparing the direct ROS entrypoint and the bootstrap on the same dummy fixture produced exit 0, the same number of SIGINT signals, and a summary. This verifies only the observed graceful behavior; it does not prove timing equivalence for every workload.

Probe 01 used sys.settrace to record selected launch exceptions/returns. It captured entry, KeyboardInterrupt in LaunchService.run, SystemExit(0), and atexit, but no launch_transition even though the launch log recorded shutdown. Therefore **Python internal-transition observability is PARTIAL**. The data do not establish why the marker is missing or whether tracing was disabled.

Version 2 uses ros_entry_trace_v2.py, which records entry/exit only and does not use settrace or modify the SIGINT handler. diagnostic.launch.py registers the public OnShutdown, OnProcessStart, and OnProcessExit events, then includes the installed simulation.launch.py unchanged. No ROS or production launch files were modified. Offline direct-vs-bootstrap v2 PASS; it recorded the shutdown event and child exit 0. Each record contains mono ns, boot/PID/TID, process PID/name, reason, and return code when available.

Diagnostic event hooks incur I/O/fsync costs at lifecycle events. No overhead benchmark or native scheduler trace is available; this is not treated as a nominal qualification run, and probe timing is not used to assess safety-stop or historical runtime latency.

## Two probes run on the actual system

Exact commands: run_probe.sh and run_probe_v2.sh in ai/evidence/shutdown_runtime_diagnosis. Both used an external timeout of 70 s; internally they retained timeout -k 6s -s INT 90s and a group-cleanup grace of 7 s. The process was created in a separate session/group, with assertions that PGID=SID=child.pid and differs from the harness process group; only the group created by the probe was signaled.

Nominal world motion_safety_fixture, gui=false/headless-rendering, isolated_scan_bridge=true. Probe 01 used domain 151/partition robot_aplus_shutdown_runtime_diagnosis_01; probe 02 used domain 152/partition ..._02. Clock, scan, and watchdog status were awaited, then observed for 1 s with no commands. Arming/TF authorization was not verified; there was no re-arm or policy.

| Item | Probe 01 | Probe 02 |
|---|---:|---:|
| ROS /clock publishers at readiness | 1 | 1 |
| /cmd_vel publisher | 0 | 0 |
| /cmd_vel_policy publisher | 0 | 0 |
| Final velocity messages received | 0 | 0 |
| Watchdog status | awaiting_command | awaiting_command |
| wheel_targets_zero=false in status | 0 | 0 |
| Clock samples | 1043 | 1151 |
| Scan samples | 11 | 12 |
| Watchdog status samples | 61 | 62 |
| CLI/timeout exit | 0 | 0 |
| Gazebo exit | 0 according to launch log | 0 according to ProcessExited and log |
| Watchdog writer_joined/dropped | true / 0 | true / 0 |
| Forced SIGKILL | No | No |
| Final group members | None | None |
| Lifecycle observability | PARTIAL | PASS cho public events |
| All child processes exit cleanly | According to logs, no errors | FAIL: robot_state_publisher -2 |

There was no lease-refresh or moving-stop measurement: the watchdog had not received a command and was not armed. These measurements do not establish actual velocity stopping. The probes do not count as runs in the 10-run qualification sequence.

## Timeline probe 02

All events share CLOCK_MONOTONIC and the same boot. Helper PID/group 444, CLI PID 445, Gazebo 459, robot_state_publisher 460, bridges 461/463, create 462. Public events recorded all 5 process_started and 5 process_exited events; create exited 0 before shutdown.

| Event | Monotonic s | Since helper SIGINT |
|---|---:|---:|
| Helper signal_sent | 16243,171747553 | 0 |
| Launch OnShutdown reason ctrl-c (SIGINT) | 16243,176650379 | 4,903 ms |
| robot_state_publisher ProcessExited -2 | 16243,194429355 | 22,682 ms |
| Gazebo ProcessExited 0 | 16243,244592027 | 72,844 ms |
| Bridge 461 exit 0 | 16243,284610758 | 112,863 ms |
| Bridge 463 exit 0 | 16243,295079115 | 123,332 ms |
| CLI SystemExit 0 | 16243,303570031 | 131,822 ms |
| Helper cleanup: group empty | 16243,395863269 | 224,116 ms |

Gazebo completed before the CLI exit in this probe; there is no evidence that the premature CLI exit or Gazebo shutdown hang from the old run recurred. The code 2 or Gazebo hang in SensorsPrivate::Stop from the historical run remains unexplained.

robot_state_publisher -2 is signal termination after explicit teardown, not an in-arm watchdog fault or robot-motion failure. However, the frozen strict contract prohibits process has died and requires clean exit; launch.log contains ERROR process has died, so strict acceptance still FAILS. The criterion was not changed to relabel this result PASS.

probe_v2.py summary.json reports PASS for the scope checked by the script: wrapper/Gazebo/summary/group cleanup; it does not check each child process return code. The raw summary was preserved, and gazebo_shutdown_02/independent_review.json distinguishes harness PASS, lifecycle events observable, Gazebo shutdown PASS, and strict all-child clean-exit FAIL. No rerun was made to replace the failure.

Multiple SIGINT paths remain a hypothesis from the logs and earlier dummy evidence; no signal-sender/native evidence establishes them at process 460. The signal target/timeout was not changed and robot_state_publisher was not patched. The cause of -2 remains UNRESOLVED in this probe.

## Regression and Gate 1

Current run: 161 pytest PASS, one matplotlib Axes3D warning; robot_aplus_description and robot_aplus_simulation builds PASS; py_compile for production/diagnostic Python and git diff --check exited 0. Exact commands/exits: ai/evidence/shutdown_runtime_diagnosis/regression.sh, regression.exit, pytest.log, colcon.log, and bootstrap.exit.

- PASS: bootstrap fixtures, public lifecycle-event observability, observed no-command isolation, actual watchdog finalization, and group cleanup in both probes; current regression.
- FAIL: strict all-child clean-exit probe 02 because of robot_state_publisher -2. The old frozen qualification still records run_02 FAIL; its label was not changed.
- BLOCKED: Gate 1 and 10/10 qualification; the historical 304,510 ms expiration, 318,592 ms publish, and code 2/Gazebo hang remain UNRESOLVED.
- NOT RUN: more Gazebo after the new failure, new qualification, current reset/re-arm, moving-stop/SAC/PPO navigation/training/benchmark.

Raw command/topic/clock/scan/status/entry/process/lifecycle logs are in ai/evidence/shutdown_runtime_diagnosis/gazebo_shutdown_01 and gazebo_shutdown_02. raw_manifest.json preserves the captured raw data; final_process_audit.json confirms no process from either partition remains running. Exact Git status and the complete tracked diff are stored with the evidence. The working tree remains uncommitted, with no push/merge/main/Overleaf/checkpoint changes.

The next small step proposed for review is an offline signal-delivery fixture with an independent process lifecycle, to determine why a child receives signal termination. There is no evidence supporting a change to command path, QoS, or acceleration limits. Gate 1 is not ready for further motion or qualification.


## Offline signal-delivery fixture after review

Ran verify_signal_delivery.py without Gazebo or ROS robot nodes. It used the same timeout -k 6s -s INT 90s and public launch events; target=leader sent exactly one SIGINT to the actual CLI PID after checking PPID/PGID/start_ticks, while target=group sent exactly one killpg request to the fixture group. The production signal target was unchanged. Dummy handled mode installed a handler that recorded entry and exited 0 after 100 ms; default mode explicitly set SIG_DFL to compare signal termination.

| Case | Wrapper exit | Child exit | Handler entries | Child summary | Fixture result |
|---|---:|---:|---:|---|---|
| leader_handled | 0 | 0 | 1 | Yes | PASS |
| group_handled | 0 | 0 | 3 | Yes | PASS |
| leader_default | 0 | -2 | 0 | No | PASS, expected signal termination |
| group_default | 0 | -2 | 0 | No | PASS, expected signal termination |

All four cases produced the expected OnShutdown/OnProcessExit events, ended with an empty group, and required no escalation. Signal sender/kernel siginfo was not captured; the three handler entries cannot be assigned precisely to the three forwarding layers. This is a causal check within the fixture: the explicitly selected handler mode changed the exit result. A SIGINT request to the launch leader is sufficient to cause a child with SIG_DFL to exit -2; therefore, a multiple-SIGINT hypothesis is not required to produce this exit type. This does not establish the actual handler state or signal source for robot_state_publisher in probe 02.

Command: source /opt/ros/jazzy/setup.bash; python3 ai/evidence/shutdown_runtime_diagnosis/verify_signal_delivery.py. Exit 0 is recorded in signal_delivery.exit; raw data and summary are in signal_delivery/. py_compile for the new scripts and git diff --check exited 0. The full regression of 161 pytest and two builds from the previous run still applies because production code was unchanged; the full suite was not rerun after adding only fixture evidence. The historical/default runner FAIL from the previous run and strict probe 02 FAIL remain unchanged.

Gate 1 remains BLOCKED. There is no basis to change the production signal target, timeout, or contract. No further Gazebo, qualification, re-arm, or motion was run after probe 02 failed. The next item to establish is the actual signal/handler lifecycle of robot_state_publisher, if a new probe is approved; the dummy result must not be generalized into a root-cause fix for the historical failure.


## Final review via Chrome

The results of the four signal fixtures were sent and the ChatGPT response was read. The review agreed that the offline fixtures PASS but do not prove the actual RSP signal/handler lifecycle; probe 02 strict clean-exit FAIL and Gate 1 BLOCKED remain unchanged. There is no basis to change the production signal target or timeout. The focused offline review was closed, with no qualification or motion started. The response is advisory review, not a substitute for evidence or user authorization.


## Verified single shutdown owner fix

See shutdown_owner_verification.md and ai/evidence/rsp_signal_diagnosis. Native evidence from the actual RSP proved that group SIGINT creates three delivery paths (harness, timeout, ROS CLI), while leader-only delivery creates one. The harness was changed to use pidfd_send_signal to the verified CLI child, while retaining the GNU timeout/group fallback and all safety limits. 168 pytest, two ROS builds, native single-delivery proof, and independent fallback PASS. One strict zero-only integration on the actual configuration PASS; maximum lease age at receipt was 128,815 ms; all commands zero, correlated stop, trace drop0, and all children exited cleanly. The initial prefix-configuration error is preserved separately and was rejected before ROS/Gazebo; there was no runtime retry. Historical failures remain UNRESOLVED. The 10/10 qualification and motion on this version had not been run as of this review.


## RuntimeError and new run teardown - 2026-12-06

The new trace ai/evidence/supervisor_candidate_recovery/take-22100.jsonl identifies the subscription /tf (tf2_msgs/TFMessage) in worker PID/TID 22100. SIGINT was sent 72,946 microseconds after native take_message began; RuntimeError occurred 613,526 microseconds after SIGINT, with the same CLOCK_MONOTONIC and boot ID. This strongly supports a shutdown-signal/take race in the diagnostic reproduction, but there is no kernel/native stack to establish the internal pybind mechanism.

Cooperative shutdown replaces the default rclpy handler with an Event handler and shuts down after spin_once returns. The three current worker-readiness runs exited with code 0, did not arm, and did not reproduce the take exception. Strict zero-only runs zero_cooperative_01 and zero_postfix_02/03 had zero final commands, lease gaps below 300 ms, and clean shutdown. zero_postfix_04 passed preflight assertions, but Gazebo gz-1 did not exit after SIGINT followed by SIGTERM within the grace period; the wrapper sent SIGKILL, and there was no final watchdog summary. This is a new lifecycle blocker with an unknown cause; it must not be combined with the remediated RuntimeError or historical 304,510/318,592 ms issues.

The current iteration had 3 strict preflight clean PASS; run 4 passed safety preflight but failed/incompletely recorded completion/instrumentation, so testing stopped and it does not count toward 10/10. 192 pytest, 2 ROS builds, py_compile, and git diff --check PASS. Raw logs are at ai/evidence/supervisor_candidate_recovery/. No motion, push/merge/commit, or Overleaf edits occurred.

## Single zero-only shutdown diagnostic - 2026-12-06

Exactly one actual simulation ran at ai/evidence/supervisor_candidate_recovery/zero_shutdown_diag_01/simulation_run_01. Two earlier failed invocations stopped before ROS/Gazebo; details are preserved in setup_attempts.md.

Configuration: Ubuntu 24.04 / WSL boot ea28c212-0d30-44cc-b9fd-3ed571f00fdf, Python 3.12.3, ROS Jazzy, Gazebo Harmonic 8.15.0, rmw_fastrtps_cpp, ROS_DOMAIN_ID=203, partition robot_aplus_qualification_shutdown_diag_01, discovery LOCALHOST, world motion_safety_fixture. External harness timeout 120 s, launch timeout 90 s, shutdown grace 7 s. There was no policy worker/candidate/nonzero command.

The actual plugin in Gazebo PID 31369 was confirmed through /proc maps; hash 520ce83d922809871fd310513f133635a03364d169e6e356660a1e38a5254fcb matches expected. Supervisor PID 31516 recorded runtime path ai/src/robot_aplus_rl/ros_shutdown.py, hash 816f92258f6435f975b59d7e81a834a3845c7eceee3c082dfaf0b41377f00d97; supervisor source hash 4bbc42307ceb93e92fac1c22fb8c41c9502023656deac87cb14a266df6051c7d.

Preflight PASS, exit 0; 360 scan rays, clock epoch 0, simulation time 6.952 s at pre-stop. Owner at the gate was command_safety_supervisor; GID 010ffb461c7b55220000000000001a03 matched process identity. _NODE_NAME_UNKNOWN_ metadata appeared briefly during discovery but was not accepted; at the gate the name and GID were valid and stable.

Explicit arming was accepted; zero-command observation lasted 1.001607 s. The supervisor recorded 488 publish call/return pairs, with linear-x/angular-z both 0. The watchdog recorded 126 receive/126 refresh, maximum command age 120.766 ms (<300 ms), 718 status messages, no expiry, and no wheel_targets_zero=false. CSV recorded 68 final /cmd_vel rows, all zero. Stop event preflight-31296: trigger 71560.266301709 s, downstream receipt 71560.266947 s, ACK 71560.267638437 s; trigger-to-receipt 0.645291 ms. Status confirmed emergency_stop and wheel_targets_zero=true.

Lifecycle used CLOCK_MONOTONIC and the same boot ID. Harness 31316 sent exactly one SIGINT to launch CLI PID 31317. Grace began at 71565731734396 ns; launch wait returned at 71565940960381 ns, or 209.226 ms; cleanup completed at 71565949974918 ns. Exit 0, group empty, no escalation/SIGKILL. Watchdog markers included sequence 1-14: destructor entry; StopTrace request; writer stop/exit/join; summary write; StopTrace return; final marker plugin_destructor_body_pre_close. StopTrace took 0.616 ms, writer join 0.263 ms, summary write 0.252 ms. Watchdog summary sequence 254, dropped 0, writer_joined=true. Supervisor summary 2259 events, dropped 0, completed=true. There were no marker errors.

This result confirms instrumentation worked and shutdown was clean in this run; the historical zero_postfix_04 stall did not recur, but its root cause remains UNRESOLVED. This run does not count toward qualification; safety thresholds were unchanged. Gate 1 remains BLOCKED; SAC/PPO motion NOT RUN. Watchdog 300 ms and stop threshold 0.85 s are unchanged; this was not a moving-stop test.

Regression before the diagnostic: pytest exit 0 with 192 progress dots; NumPy/OpenCV ABI and Matplotlib Axes3D warnings are retained in the log. Two package colcon builds, py_compile, and git diff --check exited 0. Raw data and diagnostic_summary.json are in the run directory.
