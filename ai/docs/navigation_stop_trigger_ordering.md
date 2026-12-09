# Stage C-SIM — trigger and stop-command ordering

Date 2026-12-07, branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158.

## Results

| Item | Result | Evidence |
|---|---|---|
| Checkpoints used for PPO and SAC | **PASS**. The two seed 0 files in the Windows projects directory have SHA-256 values matching the Stage A records. Both deterministic CPU replays completed with exit 0. | [SHA-256](../evidence/stage_c_checkpoint_recovery_20261207_01/checkpoint_sha256.txt), [PPO](../evidence/stage_c_checkpoint_recovery_20261207_01/ppo.json), [SAC](../evidence/stage_c_checkpoint_recovery_20261207_01/sac.json) |
| Zero-only pre-arm and independent abort | **PASS**, exit 0. Both layers accepted arm at epoch 0. 220 final commands were zero, pose/yaw deviation was 0, maximum watchdog status age was 71,536 ms. The Gazebo abort service returned success. | [Result](../evidence/stage_c_requalification_zero_20261207_01/run_output/result.json), [abort](../evidence/stage_c_requalification_zero_20261207_01/run_output/independent_abort_events.jsonl) |
| Moving-stop 0,5 s at 0,02 m/s | **FAIL**, exit 1. There was one supervisor nonzero publish call after the trigger and one nonzero wheel-target sample after the trigger. | [Result](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/result.json), [supervisor](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/supervisor.jsonl), [watchdog status](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/watchdog_status.csv) |
| Artifact preservation on FAIL | **PASS in the actual failure branch**. All four critical artifacts were saved, including 334 odometry samples, 211 final-command samples, and 677 watchdog-state samples. | [Snapshot](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/exception_stop_observation.json) |
| Policy and Nav2 pilot with this configuration, benchmark 300 × 3 | **NOT RUN**. Gate B1b/C1 **BLOCKED**. | [Checklist](navigation_benchmark_checklist.md) |

## Why the new pulse provided sufficient motion

In the old 0,2 s test, the interval from the watchdog receive near the first nonzero command publication to the last receive before the trigger was only 31 ms in simulation time. The three nonzero wheel-target samples before the trigger spanned 14 ms in simulation time. Time correlation only supports window-based estimates, because Twist has no ID. With the DiffDrive acceleration limit of 0,12 m/s², reaching the odometry threshold of 0,005 m/s from rest requires at least approximately 41,7 ms of simulation time in the limiter model. This explanation is consistent with the insufficient-excitation data from the old run. The old run's odometry CSV still cannot be recovered. [Gazebo DiffDrive](https://gazebosim.org/api/sim/8/classgz_1_1_1sim_1_1systems_1_1DiffDrive.html), [old result](navigation_runtime_gate_update.md).

The new 0,5 s test window is within the runner's existing cap. Target velocity remains 0,02 m/s and angular velocity is 0. The runner rechecks the monotonic deadline after waiting and before sending a candidate. The new run measured 0,01422 m/s odometry before the trigger and maximum Gazebo displacement of 1,253 mm, confirming the pre-stop condition missing from the old run.

## Direct cause of the new run's FAIL

The reference is the monotonic timestamp of the saved trigger file, corresponding to event stagec-bounded-stop-174697. The file reference is immediately after the initiation timestamp in the runner, so the latencies below are relative to the saved reference. All publishers and the watchdog were checked to share the same boot ID. No inference is made that a ROS Twist is the same packet as a particular Gazebo command.

| Event | After trigger |
|---|---:|
| Supervisor timer started | 0,794 ms |
| Supervisor actually called publish sequence 192, 0,02 m/s | 7,947 ms |
| Observer received a final command of 0,02 m/s | 9,731 ms |
| Supervisor processed the stop callback with the same event ID | 11,433 ms |
| Supervisor called zero publish | 11,547 ms |
| Watchdog received the stop with the same event ID | 499,183 ms |
| Independent abort returned success | 748,411 ms |

The timer callback ran before the stop callback and used a still-fresh candidate. Publish sequence 192 was recorded after the trigger reference and before the supervisor recognized the stop. The direct cause was therefore the interval between the trigger from the test process and the supervisor processing the stop in the executor. This trace establishes event ordering, but does not separate DDS delivery from executor waiting. No nonzero publication was recorded after the supervisor processed the stop. The historical results of 304,510 ms and 318,592 ms remain **UNRESOLVED**.

Replaying only the motion portion with the original verifier shows that the robot reached the sample starting the stopped state after 27,160 ms by Gazebo and 80,998 ms by odometry, with a simulation dwell of 0,20 s. Corresponding drift distances were 0,168 mm and 0,338 mm. Those values meet the physical thresholds of 0,85 s and 40 mm. The nonzero command after the trigger still violates the independent criterion and the original result remains **FAIL**. [Trace analysis](../evidence/stage_c_requalification_moving_stop_20261207_01/offline_stop_analysis.json), [odometry](../evidence/stage_c_requalification_moving_stop_20261207_01/run_output/odometry_samples.csv).

## Decision

The missing-checkpoint condition has been resolved, and quantitative evidence of motion, deceleration, and stopping is available. The gate still lacks a guarantee of ordering between stop and final publish authority. For a trigger sent from another process, merely ordering timers or adding callback priority cannot handle an event that has not yet reached the supervisor. A scheduled stop needs an authority-revocation deadline acknowledged by both layers before commands are issued, retaining the external trigger reference and cross-checking the trace of issued commands, while an unexpected emergency stop requires continued measurement of request issuance, recognition, latch, and actual stopping times. No new deadline has been implemented, no scoring criteria have been changed, and 300 ms / 0,85 s remain unchanged. Motion testing was stopped after the mandatory failure.
