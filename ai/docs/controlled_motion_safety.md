# B75–B80: motion stopping evidence and fail closed state

The `arc_emergency_stop` test uses world `motion_safety_fixture`, an external abort process independent of the policy/supervisor, downstream Gazebo e-stop and an external timeout. Before motion: the supervisor is the sole owner of `/cmd_vel`; the fixture is the sole publisher of `/cmd_vel_policy`; each Gazebo topic `/model/robot_aplus/cmd_vel` and `guarded_cmd_vel` has one publisher; the watchdog is already `zero_only`; arming succeeds with clock 1, fresh inputs/TF, epoch 0. Velocity, acceleration, watchdog and stopping limits are unchanged.

| Quantity | Observation | Limit |
|---|---:|---:|
| Odom before trigger | 0,0200 m/s; 0,0400 rad/s | Within the verified envelope |
| Gazebo before trigger | 0,0200 m/s; ~0,0430 rad/s measured from pose | Actual motion present |
| Trigger → Gazebo pose confirms stop | 0,004883 s wall monotonic | ≤0,85 s |
| Trigger → odometry confirms stop | 0,020424 s wall monotonic | ≤0,85 s |
| Displacement after trigger | 0,000344 m Gazebo; 0,000420 m odom | ≤0,04 m |
| Rotation after trigger | 0,000755 rad Gazebo; 0,000840 rad odom | ≤0,03 rad |

Stop confirmation requires odom velocity ≤0,003 m/s and ≤0,005 rad/s, Gazebo pose stable for at least 0,20 s simulation time and at least four samples. `gazebo_pose.csv`, `odometry.csv`, `supervisor_commands.csv`, `fault_request.json`, `gazebo_arm_request.json`, watchdog/launch/supervisor logs are available in `../evidence/sac_motion_qualification/arc_stop/`. Only one short motion test was performed in this round.

In `policy_preflight_updated` FAIL, the watchdog continued to hold `wheel_targets_zero=true`, did not arm, and latched `expired` at command age 300,678 ms after the supervisor crashed. Pose was unchanged across 65 status samples. This is observed fail closed behavior for a session without motion; it does **not** prove SAC stops from nonzero velocity. The correlated stop in the first preflight was PASS; the updated preflight failed before that step. There is no evidence of SAC sending valid commands, moving or stopping, so all are **NOT RUN**.

The 0,85 s threshold was applied unchanged to the arc test. The 300 ms watchdog remains unchanged. No unexpected re-arm occurred in the arc test (the supervisor log contains one arm); the FAIL preflight had 0 arms. No duplicate publishers appeared in the two PASS preflights; the FAIL attempt lacks an endpoint snapshot at the assertion point and requires separate investigation. Failure evidence is preserved unchanged.


## Addendum — motion envelope with persistent Gazebo arm client (2026-12-08)

Positive and negative combined arcs were reverified at 0.02 m/s and ±0.04 rad/s with 0.5 s command windows and the independent abort path. Gazebo/odometry stop latencies were 15.461/33.364 ms (positive) and 20.189/21.631 ms (negative), all below the unchanged 0.85 s criterion. The one bounded SAC policy smoke also stopped in 8.823/145.215 ms (Gazebo/odometry) and had no nonzero final commands after stop. The latest SAC pose moved only 0.733 mm; it did not reach the goal. Details and traces: [bounded requalification](b1b_bounded_policy_motion_qualification_2026-12-08.md).


## Addendum — distinguishing target propagation from stopping time (2026-12-08)

The PPO 0,8 s run has one stale Gazebo target sample after the deadline but before the supervisor receives and processes stop. The zero command was published at +5,079 ms; the target latched zero at +23,423 ms. Gazebo and odometry stopping conditions under the existing verifier both PASS within 0,85 s, with a 0,20 s simulation time dwell; no nonzero final /cmd_vel after terminal and no target reactivation. The original integrated run remains **FAIL** because of the harness immediate-zero assertion; the offline re-analysis **PASS** does not relabel that run. The harness has been corrected but motion has not been re-run. The integrated PPO gate remains **BLOCKED/NOT REVERIFIED**. [Report and raw trace](b1b_ppo_bounded_stop_harness_correction_2026-12-08.md).
