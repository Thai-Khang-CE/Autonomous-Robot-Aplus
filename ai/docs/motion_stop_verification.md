# B22–B24 — Verification of stopping from motion in Gazebo

## Setup and gates before execution

Fixture `motion_safety_fixture.sdf` has four walls, the robot at the origin and the command path through the supervisor. The harness publishes a forward pulse of **0,025 m/s** on `/cmd_vel_policy`, angular 0, without loading PPO/SAC. The simulator only allows arm in the fixture after receiving a fresh zero, with separate limits of 0,03 m/s, angular 0, a 2 second arm window and an XY boundary of 0,09 m. Normal worlds retain zero-only. The watchdog uses a 300 ms steady lease and fault latch. An external process schedules a Gazebo Transport e-stop call after 2,6 seconds, independently of the worker/supervisor/ROS bridge. Launch and probe also have external timeouts.

Preflight confirms exactly one publisher on each route and that direct e-stop in Gazebo responds, latches and records two zero wheel targets when data is available. The harness requires matching fingerprints for the plugin, SDF and Xacro before each motion attempt. Each attempt uses ROS discovery LOCALHOST, a new domain and a private Gazebo partition. The bridge config is unchanged, with an added one-way odometry read bridge, remapped to `/qualification/odometry`, to retain measurement after SIGKILL of the main bridge. There is no command path through the measurement bridge.

## Criteria and measurement method

- Prove nonzero velocity immediately before the fault in **both** odometry and velocity derived from Gazebo pose. The minimum motion threshold is 0,008 m/s. The pulse is only held for another 0,16 seconds after odom exceeds 0,014 m/s to obtain enough samples.
- Timeout/process-loss/e-stop cases must drop below 0,003 m/s and remain stable for at least 0,20 s of simulation time. For Gazebo pose, the stable segment must have zero wheel targets and a displacement range ≤0,0006 m within the observation window. Time from fault injection to the start of the stop window ≤0,85 s wall and post-fault distance ≤0,04 m at each source. These thresholds were set before motion.
- The Gazebo watchdog reads the world pose of the actual entity in the simulator. Odometry comes from DiffDrive through a separate read route. Timing uses monotonic on the same machine, Gazebo pose has a simulator timestamp; odom velocity belongs to a sampling window and is not instantaneous velocity.

## B23 — Four independent faults

| Fault | Pre-fault speed, odom / Gazebo (m/s) | Stop time, Gazebo / odom (s) | Post-fault displacement, Gazebo / odom (mm) | Decisive evidence |
|---|---:|---:|---:|---|
| Candidate timeout | 0,0250 / 0,0250 | 0,312 / 0,334 | 4,03 / 4,05 | PASS. Supervisor switches to `stale_command`, watchdog remains `leased` receiving zero. |
| SIGKILL supervisor | 0,0232 / 0,0244 | 0,292 / 0,314 | 3,91 / 4,14 | PASS. Watchdog `expired` and zero setpoints. |
| SIGKILL main bridge | 0,0250 / 0,0250 | 0,280 / 0,301 | 7,18 / 6,98 | PASS. Watchdog `expired`. The odom-only measurement bridge remains active. |
| Direct Gazebo E-stop | 0,0250 / 0,0250 | 0,369 / 0,396 | 6,43 / 6,40 | PASS. Candidates continue to be sent while calling e-stop to isolate the cause. Watchdog latches `emergency_stop`. |

Final odom speed in all four cases is zero within tolerance. E-stop time is measured from creation of the Transport request, including client overhead. 0,396 s and 7,18 mm are the observed maxima across the four faults tested with this pulse, not guaranteed limits for Gazebo at other speeds.

## B24 — Pause/resume

**PASS for preventing reactivation, FAIL for the 0,85 s wall-time criterion if applied to the entire pause interval.** The most synchronized run is saved in `pause_resume_verified/`. The probe pauses while the robot is moving, holds the latch, waits until the candidate timestamp is older than 330 ms and replays that candidate after resume. All wheel targets after latch are zero. Gazebo pose deviates by at most **0,023 mm**. 0,36 s of simulation time was observed after resume. The first odom sample has 0,0175 m/s from a sampling interval spanning the pause. From the next sample, velocity drops to approximately 2,24×10⁻¹² m/s and stays below the 0,003 m/s threshold. These are stop data; no old command was observed to restart motion.

Wall-time from latch to stable odom is **1,124 s**, including the simulator pause and resume overhead. The initial probe exited 1 at that time comparison. Another attempt could not arm because the lease expired while stationary; the simulator refused arm and there was no motion. Reanalysis of the two CSVs from `pause_resume_verified` using `verify_pause_no_restart` exited 0 and retains `pause_wall_deadline_met=false`. The raw log is `pause_reanalysis.log`. No additional pulse was run merely to shorten the pause time.

## Evidence

Command `timeout -k 12s 50s python ai/scripts/qualify_gazebo_stop.py --phase <phase> --output <dir> --preflight <fingerprint>`. stdout, fault/service, watchdog, `gazebo_pose.csv`, `odometry.csv` and `supervisor_commands.csv` are saved in `~/robot_aplus_ws/motion_safety_evidence/`. Configuration data and synthetic commands are not used as a benchmark.
