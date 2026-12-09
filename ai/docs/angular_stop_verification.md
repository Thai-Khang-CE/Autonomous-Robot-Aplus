# B29: angular motion stopping in Gazebo

Four in-place rotation runs in motion_safety_fixture.sdf use **+0,05 rad/s** pulses, with zero translational velocity. Candidates go only to /cmd_vel_policy; the supervisor exclusively owns ROS /cmd_vel; the bridge exclusively owns Gazebo /model/robot_aplus/cmd_vel; the watchdog exclusively owns the DiffDrive guarded topic. [Preflight](../evidence/safety_gate/preflight_status.log) confirms one publisher per route, direct e-stop, zero wheel targets and fingerprints for the binary, fixture, Xacro, bridge. The watchdog allows rotation only in the fixture: |ω| ≤ **0,08 rad/s**, |yaw| ≤ **0,12 rad**, maximum arm duration **2 s**, lease **300 ms**. External abort is scheduled after **4 s**, launch and probe have external timeouts.

Thresholds **set before angular motion**: odometry and velocity derived from Gazebo pose yaw ≥ **0,02 rad/s** immediately before fault; decrease to ≤ **0,005 rad/s** and hold for **0,20 s simulation time**; fault to the start of the stable interval ≤ **0,85 s wall** for both sources; residual rotation after fault ≤ **0,03 rad** for both. Zero wheel targets, no nonzero translational commands. Gazebo yaw comes from ECS pose, odometry yaw from quaternion; odometry angular.z is taken directly from DiffDrive.

| Fault / raw log | ω before fault odom / Gazebo (rad/s) | Gazebo / odom stop (s wall) | Residual rotation Gazebo / odom (rad) | Watchdog | Result |
|---|---:|---:|---:|---|---|
| [Candidate timeout](../evidence/safety_gate/angular_candidate_timeout_status.log) | 0,0500 / 0,0537 | 0,281 / 0,324 | 0,005263 / 0,004950 | leased, supervisor stale_command | **PASS** |
| [SIGKILL supervisor](../evidence/safety_gate/angular_supervisor_loss_status.log) | 0,0500 / 0,0538 | 0,292 / 0,341 | 0,007356 / 0,007550 | expired | **PASS** |
| [SIGKILL bridge](../evidence/safety_gate/angular_bridge_loss_status.log) | 0,0500 / 0,0538 | 0,282 / 0,327 | 0,010256 / 0,009550 | expired; odom-only bridge still running | **PASS** |
| [Gazebo e-stop](../evidence/safety_gate/angular_emergency_stop_status.log) | 0,0500 / 0,0538 | 0,021 / 0,051 | 0,000053 / 0,000850 | emergency_stop | **PASS** |

Observed maxima: **0,341 s**, **0,010256 rad**. Final odometry velocity in all four is **0 rad/s**. Each evidence directory contains raw [pose](../evidence/safety_gate/angular_bridge_loss_status/gazebo_pose.csv), [odometry](../evidence/safety_gate/angular_bridge_loss_status/odometry.csv), command, watchdog and supervisor logs. The supervisor run before the measurement-window correction lacked 0,20 s; the subsequent run was rejected by the lease before arm, without motion. They are outside the repo at safety_gate_evidence and do not count as PASS.

Command for each run: timeout -k 12s 65s python ai/scripts/qualify_gazebo_stop.py --phase angular_PHASE --output DIR --preflight approved_fixture.json; source ROS Jazzy/overlay and use a separate domain/partition. All four final runs exit 0. Overlay build with colcon for robot_aplus_description and robot_aplus_simulation exit 0.

**NOT RUN:** negative rotation, other angular speeds, simultaneous translation and rotation, pause during rotation, PPO/SAC, closed-loop navigation, hardware. The results are not a guarantee of braking outside the fixture.
