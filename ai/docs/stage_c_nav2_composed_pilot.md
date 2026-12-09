# Stage C-SIM — Nav2 pilot profile and command synchronization

Date 2026-12-07. Branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

## Configuration and scope

- Trial Nav2 composition using a ROS 2 isolated container, retaining the same planner, controller, parameters, lifecycle nodes and topic remapping. The ROS supervisor and Gazebo watchdog remain independent. Composition is a separate option recorded in the result and is not enabled by default. [Nav2 Jazzy composition](https://docs.nav2.org/jazzy/tutorials/general_tutorials/adding_a_nav2_task_server/).
- A copy of the pilot world uses a 2 ms physics step and changes only the step duration. LiDAR at 30 Hz is restricted to the Stage C validation world. The frozen benchmark remains unchanged. The world copy, map, manifest and wrapper are in the evidence directory. The pilot retains limits of 0,02 m/s, ±0,04 rad/s and a goal 0,60 m away.
- The zero-only window requires a full 15 s and data no older than 300 ms. Native Gazebo abort is prepared in a separate process before reporting ready and is probed while disarmed. The 300 ms watchdog, 250 ms abort heartbeat and 0,85 s stop limit remain unchanged.

## Gates executed

| Run | Result |
|---|---|
| composed_zero | FAIL before arm. The upstream launch requires True/False for the Python expression. Jazzy compatibility was fixed and the old log preserved. |
| composed_bool_zero | FAIL before downstream arm. The observer had seen the clock, but the supervisor's independent topology probe had not returned a result. |
| composed_readiness_zero | Supervisor and watchdog armed after reading readiness directly. FAIL scan stale. |
| composed_native_abort_zero | Native abort latched the watchdog approximately 80 ms after the trigger. The session still FAIL due to map → odom TF approximately 311 ms old. |
| composed_step2ms_zero | Median scan gap 96 ms, compared with approximately 145 ms in the preceding nearby 1 ms session. Still FAIL due to TF exceeding 323 ms. These are sequential sessions and are insufficient to attribute the entire improvement solely to the physics change. |
| composed_step2ms_30hz_zero | PASS 15 s. Max gap native scan 186,7 ms, ROS scan 174,5 ms, map → odom TF 204,9 ms. Final commands and pose were all zero. |
| arc_left and arc_right | PASS moving-stop with the same world/scan. Gazebo times respectively 19,75 and 18,64 ms, odometry 64,31 and 42,30 ms. No nonzero command after the deadline. |
| nav2_pilot | FAIL. Advanced 0,139 m according to ground truth, remaining goal distance 0,461 m at the last observation before failure, outside the 0,25 m region. An actual command led the observer clock by 6 ms, causing the adapter to stop. |
| clock_barrier_zero | PASS 15 s after the fix. Max gap native scan 86,5 ms, ROS scan 88,0 ms, map → odom TF 84,3 ms. |

## Timestamp error in the first pilot

The adapter received a command stamped 32,660 s at wall 154684,991838. The observer was at 32,654 s and recorded clock 32,660 s at wall 154685,004821, approximately 13 ms after command delivery. The stamps belong to the same epoch. The old adapter rejected it immediately and did not forward the faulty command. Gazebo acknowledged native abort approximately 96 ms after the failure event; the snapshot recorded final velocity zero. [Original Nav2 commands](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot/nav2_commands.csv), [original trajectory](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot/episode_trajectory.csv).

The new adapter holds only one command whose stamp leads the clock by at most 20 ms of simulation time within a wait window shorter than 50 ms monotonic. The command is reconsidered only when the clock itself reaches the stamp. An epoch mismatch, expiry or overlapping request is rejected. Data age of 300 ms and velocity limits are still checked. Replay tests cover clock continuation, clock rewind and timeout. Pre-arm readiness uses the supervisor's read-only service and still explicitly calls arm exactly once. [339-test regression](../evidence/stage_c_nav2_composition_20261207_01/pytest_clock_barrier_full.log).

The Nav2 container reported SIGSEGV during cleanup of the first pilot, after abort had latched. The teardown failure is preserved and its cause remains unknown. [Nav2 log](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot/nav2_launch.log).

## Pilot run after clock synchronization

The nav2_pilot_clock_barrier run processed 3.206 Nav2 commands and recorded no rejected command. The robot travelled 0,37390 m according to the trajectory, stopping with a ground-truth goal distance of 0,253228 m. The acceptance configuration requires at most 0,25 m followed by a stationary hold of 1 simulation second. The supervisor stopped at a radius of 0,25 m based on odometry, while ground truth remained outside. At the end of the 180 wall-second limit, the simulator had reached only 109,986 s since world boot, short of the episode's full 120 simulation seconds. The wrapper ended with exit 137 during cleanup. This was an incomplete pilot aborted at the wall-time limit, not a 120 s policy timeout or success. [Trajectory](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_clock_barrier/episode_trajectory.csv), [failure event](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_clock_barrier/failure_event.json).

The internal Nav2/ROS safety goal radius in a separate pilot configuration was set to 0,24 m. A 10 mm margin was chosen against the approximately 3,2 mm observed discrepancy, retaining the 0,25 m ground-truth condition. This value is passed only to Nav2's dedicated safety goal topic. The default PPO/SAC configuration remains unchanged. [Pilot parameters](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_goal_margin.json).

The initial margin_zero session FAIL before arm. A synchronous probe in the runner waited 1,5 s; the observer's watchdog callback stopped receiving data during that interval while Gazebo advanced by more than 1 simulation second. The watchdog remained zero_only, with no evidence that E-stop had latched. The fixed runner obtains the independent abort process's read-only probe acknowledgment from the verified ready receipt. The margin_native_ready_zero session PASS 15 s with max scan gaps Gazebo 86,1 ms, ROS 81,7 ms and map → odom 81,4 ms. [New result](../evidence/stage_c_nav2_composition_20261207_01/margin_native_ready_zero/result.json).

## Pilot reached the goal and teardown failure

Run nav2_pilot_margin **PASS** according to ground truth, exit 0. After 65,374 simulation seconds from arm, the robot was **0,243628 m** from the goal, stationary for **1,012 simulation seconds** and had travelled a total of **0,386741 m**. No contact was recorded. Stop verification recorded **8,353 ms according to Gazebo** and **19,268 ms according to odometry** from the terminal trigger, with no nonzero command after the trigger. There were 1.937 accepted Nav2 commands, 0 rejected and 0 deferred. The defer branch was verified through replay/test and was not activated in this PASS run. [Result](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_margin/result.json), [trajectory](../evidence/stage_c_nav2_composition_20261207_01/nav2_pilot_margin/episode_trajectory.csv), [machine-readable summary](../evidence/stage_c_nav2_composition_20261207_01/successful_pilot_summary.json).

**FAIL teardown:** the Nav2 container reported SIGSEGV after the robot was stationary. The following zero-only verification sent SIGINT only to the launch owner via pidfd and still reproduced the failure. Therefore signaling the entire process group does not fully explain the failure. Native abort and stopping within the required time were still observed. No live process belonging to the checked teardown session remained. A leftover process from the initial failed launch was cleaned up separately after checking PID, creation time and partition. [Teardown zero-only](../evidence/stage_c_nav2_composition_20261207_01/nav2_launch_owner_zero/nav2_launch.log), [cleanup receipt](../evidence/stage_c_nav2_composition_20261207_01/nav2_launch_owner_zero/nav2.cleanup.json).

**Decision:** the blocker preventing Nav2 from completing a bounded pilot has been removed. Stage C is not complete. The batch benchmark gate remains **BLOCKED** by Nav2 cleanup and missing PPO/SAC pilots on the verified profile. All 300 held-out scenarios and failure results are preserved. No benchmark success-rate figures are available. The historical causes of watchdog 304,510 ms and publish 318,592 ms remain unknown.

[Final build](../evidence/stage_c_nav2_composition_20261207_01/build_scan_cadence.log) · [Final regression](../evidence/stage_c_nav2_composition_20261207_01/pytest_completed_pilot.log) · [Git status](../evidence/stage_c_nav2_composition_20261207_01/git_status.txt).

## Teardown and PPO/SAC pilot update — 2026-12-07

Nav2 teardown on the pilot configuration PASS zero-only twice after using the Jazzy lifecycle manager patch and retaining the behavior library throughout the container lifetime. The official-source run confirmed container exit code 0 and 427 final commands all zero. In the earlier record, PPO and SAC moved and then stopped when 120 simulation seconds elapsed, neither reaching the goal. PPO stopped in the odometry goal region while ground truth remained 0,521 m away. SAC had scan `+Inf` rejected by the supervisor because its no-return configuration differed from the worker; this was synchronized and verified by replay. This pass ran zero-only only. The benchmark gate remains BLOCKED pending accurate ground-truth pilot verification and heartbeat stability across multiple sessions. [Report and raw evidence](stage_c_nav2_cleanup_and_policy_feedback.md).
