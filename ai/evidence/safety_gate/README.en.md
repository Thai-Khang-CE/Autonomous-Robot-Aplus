<!-- English translation; original record unchanged. Source: ai/evidence/safety_gate/README.md; SHA256: d63fde4e5b66368167ee2fc35197f021b8e7a487e5bd5e37141061bc34be0721 -->

# B26–B30 raw evidence

Byte copies of files from /home/nvviet05/robot_aplus_ws/safety_gate_evidence. SHA256SUMS records checksums for each raw file. The source directory also retains failed startups, no-motion attempts and trials with insufficient measurement duration; none were deleted.

- preflight_status: zero-command ownership, bridge status, direct e-stop.
- pause_resume_run4: Ruby CLI trial; raw JSON incorrectly says pass=true because pause_wall_deadline_met=false. The correct decision is FAIL against 0.85 s; see pause_resume_timing_report.md.
- pause_resume_status and pause_resume_final: the two final bridge-status trials, with pose, odometry, commands, watchdog and request timestamps.
- angular_*_status: four angular stopping trials from nonzero velocity.
- build-bridge.log and pytest_final_123.log: build and regression.

Each motion trial used a separate ROS_DOMAIN_ID and GZ_PARTITION; pulses were sent only to /cmd_vel_policy. No PPO/SAC, training or hardware was used.
