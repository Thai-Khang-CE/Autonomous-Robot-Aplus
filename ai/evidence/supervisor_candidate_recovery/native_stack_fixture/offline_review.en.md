<!-- English translation; original record unchanged. Source: ai/evidence/supervisor_candidate_recovery/native_stack_fixture/offline_review.md; SHA256: 1c94e0336c477938bf01e9814eece93ee65cc054fc8bd258460cd90814fd9f47 -->

# Comparison of the snapshot before SIGKILL
The source is zero_postfix_04/launch.log.lifecycle.jsonl, event wait_timeout. Gazebo PID 27165, start_ticks 6743344. There are 42 TIDs: 38 futex_do_wait, two epoll, one poll and one unix_stream_read_generic. Main TID 27165 calls syscall 202 with op 0x80 and expected value 2. The snapshot lacks native frame chains and lock-owner identity. Launch records that two bridges and robot_state_publisher exited while Gazebo survived SIGTERM. This data cannot identify the C++ function responsible for the hang.

Ubuntu elfutils 0.190 was extracted separately. The fixture was compiled using gcc -O0 -g. eu-stack from the parent process showed clock_nanosleep → __nanosleep → sleep → fixture_wait → main. A peer process under the same user received EPERM with ptrace_scope=1. Logs are beside the report.

An independent zero-only diagnostic used domain 207 and partition robot_aplus_qualification_native_shutdown_01. The collector was to obtain a native stack if Gazebo with the correct identity survived 3 seconds of teardown. Launch actually exited 0 after 202.872 ms from grace start, leaving an empty group, so the Gazebo-attach branch remains unverified. Stop preflight-32602 has downstream receipt and ACK. This run is not counted toward qualification. Old failures and Gate 1 remain open for investigation.

zero_shutdown_probe result: all 70 final-velocity rows are zero, with 126 watchdog receives and 126 refreshes; maximum command age 138.099 ms. Supervisor and watchdog completed their traces with dropped=0.

The sampler was checked on a separate empty-world Gazebo with no robot. The first invocation lacked the Gazebo PATH and stopped before server creation (FileNotFoundError: gz). After sourcing /opt/ros/jazzy/setup.bash, ancestor eu-stack exited 0 and captured PID 33001 native frames. While the server was running, its main TID was in pthread_cond_wait through Node::TopicInfo and SimulationRunner::Run. This is a control sample of a working server. SIGINT followed stack collection; pidfd confirmed exit within 7 s. See empty_world_sourced/native.log, result.json and inspect_empty_world.py.
