# B1b: Diagnosis of the PPO 0,8-second policy stop assertion

## Decision

**The original PPO 0,8-second integration run remains FAIL.** Offline analysis using the original trace confirms that the FAIL condition arose from an assertion requiring the Gazebo wheel target to already be zero at every sample timestamped after the terminal deadline. That condition does not correspond to the 0,85-second stop acceptance: an old target sample appeared approximately 3,4 ms after the deadline, before the supervisor processed the stop; the target reached zero after 23,4 ms and the robot met the odometry/Gazebo stopping condition within 23,4 ms. This is the confirmed cause of the harness FAIL for this run, not an explanation for historical watchdog/publish failures.

The assertion was replaced with a fail-closed condition: Gazebo must record a zero target within the same STOP_TIME threshold of 0,85 seconds, and every sample after the target has latched must remain zero. The existing physical stopping condition verify_stopping() still runs independently with a simulation dwell window of 0,20 seconds. The threshold is unchanged. No motion was rerun in this session; integration with the corrected harness remains **NOT RUN**.

## Cross-checked timeline

The supervisor and watchdog events use CLOCK_MONOTONIC, with the same boot ID 52dd9e54-ea03-480f-b64d-38c797ce6fe3. The simulation epoch is 0. ROS Twist has no message ID; events are correlated by timestamp and order, without assigning fabricated identities to individual messages.

| Event | Offset from deadline | Evidence |
|---|---:|---|
| Terminal deadline of the 0,8 s window | 0 ms | policy_command_deadline.json |
| Last Gazebo sample with a nonzero wheel target | +3,415 ms by source timestamp; observer received it at +4,056 ms | gazebo_trajectory.csv |
| Supervisor detected the stop request | +4,878 ms | supervisor.jsonl, event stop_request_detected |
| Supervisor zero publish return | +5,079 ms | supervisor.jsonl, event cmd_vel_publish_return, sequence 72 |
| Gazebo watchdog received the next command | +5,725 ms | watchdog.jsonl, event command_receive |
| Watchdog refreshed the lease | +0,077 ms after receive | watchdog.jsonl, event lease_refresh |
| First Gazebo record of a zero wheel target | +23,423 ms | gazebo_trajectory.csv |
| Full-dwell stop confirmation using Gazebo pose | +23,423 ms | replay of existing verify_stopping() |
| Full-dwell stop confirmation using odometry | +19,319 ms | replay of existing verify_stopping() |

There was only **1** nonzero wheel-target sample after the deadline; there were no nonzero final /cmd_vel samples after the deadline (**0** samples). No nonzero wheel target reappeared after the first zero sample. The stop verifier recorded residual travel of 0,481 mm by Gazebo and 0,160 mm by odometry; residual rotation was 0,001066 rad and 0,000320 rad respectively; final odometry velocity was 0. All were within the existing acceptance limits.

## Cause and limitations

The old condition threw an exception before calling the stop verifier: it treated the old downstream state during command propagation as an immediate failure. The trace shows that the supervisor detected the stop 4,878 ms after the deadline, then the zero command was published, received by the watchdog, and applied to the wheel target before the stop verifier reached the 0,85-second threshold. This confirms why the harness marked this run FAIL; it does not establish the cause of the historical watchdog expiration of 304,510 ms, publish latency of 318,592 ms, or rclpy._take_subscription error. Those historical issues remain **UNRESOLVED**.

## Changes and offline verification

- ai/src/robot_aplus_rl/bounded_motion.py: added a predicate that checks the downstream zero latch within a monotonic wall-clock limit, rejecting invalid/nonfinite/nonincreasing timestamps, malformed states, late zero, and nonzero reactivation.
- ai/scripts/verify_stage_c_navigation_prearm.py: replaced the immediate-zero assertion with the same STOP_TIME used in the verifier; the final-command zero assertion now applies to both bounded policy pulses and navigation.
- ai/tests/test_bounded_motion.py: tests propagation latency, latch persistence, malformed input, invalid timestamps, inclusive threshold, and window limits.
- offline_stop_reanalysis.py reran the exact verify_stopping() on the original trace and wrote new results to offline_stop_reanalysis.json. The original result.json was not modified.
- Offline evidence: **PASS**; the unit test has 27 cases after adding the case exactly at the 0,85 s boundary; py_compile and git diff --check **PASS** in this verification session.
- Full pytest: **PASS**, 399 passed, 1 warning, 37,46 s. Command and log: ai/evidence/estop_probe_diagnosis_20261208_01/corrected_harness_offline_regression_02/pytest.log; exit code 0.
- Two ROS packages robot_aplus_description and robot_aplus_simulation: **PASS**, colcon exit 0. Log: corrected_harness_offline_regression_02/colcon.log.
- py_compile for the harness, helper, test, and offline analyzer: **PASS**, exit 0. git diff --check and whitespace checks on the relevant untracked files: **PASS**, exit 0.
- Python 3.12.3, ROS_DISTRO=jazzy; reused PYTHONPATH from audit_sandbox/ai_source/.venv and the existing regression overlay. The attempt using system Python without this PYTHONPATH stopped during collection because gymnasium was missing (exit 1); no new package was installed and the subsequent valid verification was PASS.
- Gazebo integration rerun with the corrected harness: **NOT RUN**; the motion gate remains closed.

## Gate status

This evidence clarifies the harness error and shows that the raw run stopped safely according to the existing verifier, but does not replace an integration rerun with the corrected harness. Keep the original run as **FAIL**, the separate offline classification as **PASS**, and the integrated PPO 0,8-second gate as **BLOCKED/NOT REVERIFIED**. There was no goal completion; Stage C motion/benchmark was neither run nor authorized.


## Repository snapshot

Branch feat/gazebo-policy-adapter; HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158. No staged changes, commit, push, merge, or changes to main. The global working tree still contained uncommitted user changes and prior evidence; final snapshot: 227 porcelain entries, including 19 tracked modified, 208 untracked, 0 staged; git diff --stat: 19 tracked files, 2657 insertions, 192 deletions. Details are in corrected_harness_offline_regression_02/git_status.txt and git_diff_stat.txt.


The SHA-256 of the original result.json is preserved in the status summary: 94f33fc1ce9a09a02cf7704fea24453b5750caaeca462c6f3c50266ab329c8c1.
