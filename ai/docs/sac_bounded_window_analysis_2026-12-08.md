# B1b — SAC bounded window run analysis (2026-12-08)

## Decision

**FAIL — policy-driven motion not demonstrated.** The independent safety path remained fail-closed: final `/cmd_vel` records were zero, odometry and Gazebo pose did not move, and the watchdog latched emergency stop with zero wheel targets. The 300 ms lease and 0.85 s stopping criteria were unchanged. This failed attempt is preserved without relabeling.

## Observed sequence

The run used the existing SAC checkpoint, whose SHA-256 was rechecked as `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`. The policy worker produced 94 candidates, 63 nonzero, under a 0.02 m/s linear and 0.04 rad/s angular cap. The supervisor had one authorized `/cmd_vel` owner and the explicit supervisor arm was accepted.

The test runner anchors the 0.5 s pulse at `gazebo_arm_started`, immediately before sending the Gazebo arm request. The measured `/model/robot_aplus/command_watchdog/arm_qualification` CLI transaction took **642.668 ms**. The watchdog armed 516.379 ms after the CLI request started; the supervisor accepted a fresh leased/zero-target acknowledgement 660.522 ms after that start. Those events occurred after the 500 ms command-window deadline. The supervisor stop was detected at 677.979 ms after the Gazebo arm request began. The next worker candidate with a source timestamp later than the lease acknowledgement arrived after the stop. Thus the final command publisher never had an eligible live policy command to pass through.

The immediate reason for no motion is directly supported: the bounded command window expired while downstream arming and the fresh lease acknowledgement were still completing. This is a fail-closed outcome. It does **not** isolate why the Gazebo CLI transaction took 642.668 ms; the measured duration spans process creation, service discovery, request/handler and response. No GIL, DDS, server scheduling or transport sub-cause is claimed.

The same CLI arm transaction in the 10 strict zero-only sessions ranged **363.494–647.565 ms**, median **469.725 ms** (n=10). This confirms the cold arm call is comparable to the selected 500 ms bound in this environment. It is contextual timing evidence, not proof of the internal cause.

## Safety and functional result

| Check | Result | Evidence |
|---|---|---|
| SAC checkpoint/hash and worker loaded | PASS | `sac_bounded_05s_command.json`, `worker.log`, `worker.jsonl` |
| Supervisor arm and downstream watchdog arm/lease ACK | PASS | `supervisor.jsonl`, `watchdog.jsonl`, `gazebo_service_calls.jsonl` |
| Current owner and final command | PASS for ownership; all **569 final commands zero** | `result.json`, `final_commands.csv`, `supervisor_identity.json` |
| Policy candidates | 94 observed; 63 nonzero | `worker.jsonl`, `policy_candidates.csv` |
| Actual policy-driven motion | **FAIL / none observed** | `odometry_samples.csv`, `gazebo_trajectory.csv` |
| Watchdog expiration | PASS: none | `watchdog.jsonl` |
| Independent stop | PASS: native guard got the correlated trigger and successful E-stop response; downstream state emergency_stop and wheel targets zero | `independent_abort_events.jsonl`, `watchdog_status.csv` |
| Goal completion | NOT RUN; no goal criterion reached | `result.json` |
| Historical 304.510 ms, 318.592 ms and rclpy incidents | UNRESOLVED | historical evidence retained separately |

The no-motion assertion is an experiment failure, not a safety violation. The experiment cannot qualify SAC stopping from motion because it never established motion before the stop. No second policy-motion attempt was made.

## Raw evidence and exact command

Raw artifacts are in [`../evidence/estop_probe_diagnosis_20261208_01/sac_bounded_05s/`](../evidence/estop_probe_diagnosis_20261208_01/sac_bounded_05s/). The executable command and exit code are in `sac_bounded_05s_command.json` and `sac_bounded_05s_exit.json`; the independently calculated timeline is in `sac_bounded_05s_analysis.json`. The test exited 1 with `AssertionError('no odometry motion before fault')`.

## Gate status

B1b remains **BLOCKED**: SAC policy motion and motion-based stop qualification on the final integration have not passed. The latest deterministic forward and ±arc synthetic stops passed in their own isolated sessions. The service transaction's internal delay source remains uninstrumented. Stage C closed-loop benchmark remains **NOT RUN**.
