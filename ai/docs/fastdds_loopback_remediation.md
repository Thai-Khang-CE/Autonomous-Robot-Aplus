# Supervisor Fast DDS send-path remediation in Gazebo

## Reproduction evidence

Session `armed_replay_01_lean` used the same world, watchdog with the same SHA-256 as run 06, a 1-second zero-only arm protocol and default Fast DDS configuration. At publish number 1, before arm, the observer captured the stack of PID/TID 67729. `publish()` lasted 306,304 ms by the outer trace. Within that interval, the probe measured one 302,478 ms mutex wait in `libfastrtps.so.2.14` at return address `0x2ce588`. The exact TID's syscall recorded `FUTEX_WAIT_PRIVATE` with the same mutex address. Final commands were zero only. The watchdog lease did not expire in this session because the event occurred at startup, before the arm window and before there was a lease to maintain. Native capture can change timing, so this is fault-localization evidence; this duration is not used for safety assessment.

Disassembly comparison shows `0x2ce583` is the `pthread_mutex_lock` call and `0x2ce588` is its return location. In [Fast DDS 2.14.7 source](https://github.com/eProsima/Fast-DDS/blob/v2.14.7/src/cpp/rtps/participant/RTPSParticipantImpl.h#L267-L307), the `RTPSWriter::send_nts()` path calls `sendSync()` and acquires the participant's `m_send_resources_mutex_` before sending. Another thread in the stack is in `SharedMemTransport::find_port()` under `StatefulWriter::matched_reader_add()`. This is evidence that SHM discovery and send-lock waiting overlap in time. This trace has not read the mutex owner field to assign the exact lock-holding TID, has not reproduced the 304,510 ms expiration and does not attribute the old incident to hardware.

## Narrowly scoped configuration fix

[rmw_fastrtps Jazzy](https://github.com/ros2/rmw_fastrtps/blob/jazzy/rmw_fastrtps_shared_cpp/src/participant.cpp#L170-L192) disables builtin transports in `LOCALHOST` mode, then adds SHM and UDP itself. Therefore setting only `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` does not eliminate SHM. The first session stopped before arm when active `fastrtps_port*` mappings were detected.

The Gazebo motion-verification workflow uses a separate supervisor XML profile with Fast DDS custom UDPv4, interfaces and discovery peers at `127.0.0.1`, builtin transports disabled. The supervisor uses discovery configuration from the profile. Probe, bridge and worker retain fixture discovery mode. Each preflight checks that the actual process uses the correct profile, has DDS sockets on loopback and no Fast DDS SHM mappings before allowing arm. Two wildcard sockets 10317 and 10318 were separately verified as Gazebo Transport using a process without ROS loaded. The `shm-event-notifier` trace mappings differ from Fast DDS data mappings. One initial check stopped before arm because it misclassified them, and is retained unchanged. Profile and harness code are included in the fingerprint so old preflight certification cannot be used for the new configuration.

No changes to command owner, action scaling, ROS QoS, 300 ms watchdog or 0,85 s stop threshold. Safety contracts and motion limits retain their scope.

## Configuration control

`loopback_armed_replay_02_legacy-sampler` ran zero-only arm with the resource sampler from run 06. There were 437 trace-matched publishes, all zero, 122 refreshes, maximum command age at receive 134,201 ms. Longest publish 26,431 ms. The probe saw one 3,224 ms lock belonging to Python, no long Fast DDS lock. No expiry and no timeout. The two configurations also differ in native capture and sampling load, so the ratio of their maximum durations is not used as a performance prediction.

Evidence in `../evidence/native_publish_wait_probe/`: `armed_replay_01_lean/proc_wait_capture.json`, `analysis_armed_replay_01.json`, `analysis_loopback_armed_02.json`, `ros_profile_isolation.json`, `gazebo_isolation.json`, and logs of configuration attempts that did not pass the gate.

## Teardown fix and qualification results

The first sequence `loopback_qualification_01` stopped at run 02. The supervisor had armed, final commands were all zero, stop was acknowledged by Gazebo and there was no watchdog expiration. After the harness called `/server_control`, Gazebo process PID 69715 died with SIGSEGV in `libgz-sim8.so.8` and did not write the watchdog summary. The ROS wrapper returned 0 because it had finished cleaning up auxiliary processes. The validator still returned 1, retaining run 02 as **FAIL**, run 03–10 as **NOT RUN** for that sequence.

In [Gazebo Sim 8.15.0](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/ServerPrivate.cc#L387-L402), `/server_control` places the stop request on a separate thread. The observed failure occurred in the window calling this path, before the plugin destructor. No full mapping of the process at crash time is available to attribute a specific call location in the binary. The fix is limited to the fixture: the `FixtureShutdown` plugin only accepts a session-close request. The Transport callback marks the request, and simulation emits a stop event in `PreUpdate` on the update-loop thread. The harness calls this service after safe stop has been acknowledged by the watchdog and zero state has been checked. This is simulator closure. The emergency-stop path and watchdog remain independently active.

**Gate 1 PASS for the UDP loopback configuration and new fixture teardown.** Sequence `loopback_qualification_02` achieved 10/10 independent sessions. All ten sessions verified a single publisher owner, data and clock in the correct epoch, explicit arm, all-zero commands, correlated stop and clean Gazebo exit with complete traces. Total 4.598 zero publishes and 641 ROS observer zero receives. Maximum command age at watchdog receive was 147,974 ms, below the 300 ms threshold. Longest publish was 9,664 ms. The longest time from fixture-close request to confirmed process exit was 602,233 ms. The latter figure is teardown time, not a robot-stop measurement.

Assessment evidence for all ten sessions is in `../evidence/native_publish_wait_probe/loopback_qualification_02/qualification_summary.json` and `outcomes.jsonl`. The exact root cause of the historical 304,510 ms lease expiration remains UNRESOLVED. This sequence confirms that the replacement for the problematic send path meets preflight criteria on the just-qualified configuration. Motion on the new configuration, the 0,85 s stop-from-motion threshold and Stage C are **NOT RUN** in this round.

Final regression, same configuration: 210 pytest PASS, two ROS packages build PASS, py_compile PASS and git diff --check PASS. Commands and exit codes are in `regression_udp_teardown/`.

Git: `feat/gazebo-policy-adapter` at `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158` with 14 tracked files modified and 84 untracked entries, unstaged. See `qualification_final_git_status.json`.


## Motion update on the loopback configuration

The [new B1b qualification sequence](loopback_motion_acceptance.md) passed preflight, moving-stop, short SAC and PPO on the loopback configuration. SAC and PPO progressed toward the goal but have not reached it.
