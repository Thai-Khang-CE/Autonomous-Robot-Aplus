# B26–B30: safety gate decision

| Task | Status | Evidence |
|---|---|---|
| B26 · Inventory/preservation | **PASS** | Read AGENTS, uncommitted B1a+ diff, watchdog, supervisor, bridge, reports and raw CSV. No checkpoint, Overleaf or historical log deleted/modified. |
| B27 · Two clocks | **PASS** | [Pause report](pause_resume_timing_report.md) separates pause wall, active wall and simulation time; explains the old FAIL of 1,124 s and FAIL of 2,240 s when using Ruby CLI. Keeps the 0,85 s threshold. |
| B28 · Expiry/re-arm/pause | **PASS in fixture** | Candidate monotonic ≤0,3 s; one-way downstream status disarms on pause/error/status loss; fresh sensor/TF/clock and separate ROS+Gazebo arm. Final two pause runs PASS: 0,221 and 0,212 s wall; no nonzero ROS command after resume. |
| B29 · Angular stop | **PASS in fixture** | All four faults had real angular velocity and stopped according to both odom and pose. Maximum 0,341 s, 0,010256 rad, below 0,85 s and 0,03 rad. [Measurements](angular_stop_verification.md). |
| B30 · Regression/review | **PASS** | Colcon two packages exit 0. Command timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q: **123 passed in 45,05 s**, exit 0. [Log](../evidence/safety_gate/pytest_final_123.log). Git diff and new files checked before commit. |

**Decision:** PASS for **bounded** qualification: forward pulses at 0,025 m/s and unidirectional turns at 0,05 rad/s in the walled fixture, with supervisor, watchdog and external abort. Historical FAIL results remain preserved; the fast service path and reruns met the same threshold, without relaxing the criterion. The result does not authorize B1b or policy closed loop.

Main changes: watchdog status is bridged one-way from Gazebo to ROS; the supervisor disarms when status is no longer safe or is older than 0,3 s, and it alone publishes /cmd_vel. Arm requires fresh scan/odom/TF/clock, running ticks require sensors received after arm, candidates must be fresh. The watchdog permits only slow turns in the fixture, with yaw limit 0,12 rad, XY radius 0,09 m and arm 2 s.

Raw stdout, launch/watchdog/supervisor logs, pose/odometry/command CSV, service timing, build and pytest are in [evidence](../evidence/safety_gate/); SHA256SUMS attests to byte copies from safety_gate_evidence outside the repo. Other failure attempts remain stored in the source directory, without being overwritten.

**NOT RUN:** autonomous PPO/SAC control, closed-loop navigation, training, benchmark, hardware, negative turns, combined forward-turn motion and latency under different host loads. Separate approval and expanded verification are required before B1b.
