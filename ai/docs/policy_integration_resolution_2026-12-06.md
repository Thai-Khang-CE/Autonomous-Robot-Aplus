# Robot Aplus B1b Gate 1 Decision

**BLOCKED.** The lease-expiration mechanism in `prearm_cooperative_server_stop/run_06` has been narrowed down through the timeline. The native root cause of the wait and the separate cause of the historical 304,510 ms lease expiration remain **UNRESOLVED**.

## Results and limitations

| Status | Check | Evidence |
| --- | --- | --- |
| PASS | Runtime regression already completed in the previous session | 210 pytest, two ROS packages, compileall and diff check. See `../evidence/b1b_motion_gate_2026-12-06/final_regression_02/`. |
| PASS | SAC and PPO bounded to 0,8 s in Gazebo | Both have nonzero final commands, displacement and stop. SAC 0,004201 s by Gazebo pose and 0,027689 s by odometry. PPO 0,020010 s and 0,032099 s. Both below 0,85 s. Distance to goal decreased; neither reached the goal. |
| PASS | SAC worker loss and PPO sensor loss | Stops respectively 0,273789/0,278490 s and 0,112139/0,127917 s by Gazebo/odometry. Raw in `sac_worker_timeout_01/run/` and `ppo_sensor_loss_01/run/` in the motion gate evidence directory. |
| FAIL | `prearm_cooperative_server_stop/run_06` | Watchdog lease expired at 301,136 ms, during a 307,054 ms publish call. |
| FAIL | `trace_queue_zero_qualification/run_08` | Watchdog lease expired at 300,924 ms during a 294,369 ms publish call. The trace logger had been fixed before this session. |
| FAIL | Historical `policy_checked_10` | Watchdog lease expired at 304,510 ms. The session lacks publish/bridge traces for cause attribution. |
| NOT RUN | Root-cause fix verification and 10-session qualification on the fix | No native root-cause fix yet to evaluate. The previous 10/10 results at `actual_disarmed_native/strict_10_run_audit.json` remain valid for their configuration and execution time. |
| NOT RUN | Longer goal navigation, contact/collision in the short-motion series, Stage C benchmark | Awaiting Gate 1 closure and approval of the corresponding scope. |

Candidate starvation at the recovery boundary has been fixed, with evidence from tests and short-motion sessions. The `rclpy` failure when SIGINT interrupts native take on `/tf` has been reproduced and handled through cooperative shutdown. These two fixes have evidence separate from the timing incident.

## Lease-expiration event sequence

In `run_06`, PID/TID 37297, same WSL boot and `CLOCK_MONOTONIC`:

| Milestone | Monotonic time (s) |
| --- | ---: |
| Bridge callback before the gap | 74324,668436241 |
| Start of supervisor publish number 54 | 74324,716882760 |
| Watchdog lease expiration at command age 301,136 ms | 74324,970258849 |
| Next bridge callback | 74325,023208269 |
| Supervisor publish number 54 returns | 74325,023936945 |

Thread CPU in the call was 0,495 ms. Two samples from the exact TID during that interval recorded `futex_do_wait` and unchanged schedstat. This is evidence that the thread waited in the publish call path while command flow through the bridge was interrupted and the watchdog lease expired. These timestamps do not match individual Twists by payload. The lock, library or lock holder has not been identified.

In `supervisor_publish_futex_capture/run_01`, 30 samples match the exact window of publish number 37, with the same futex address and op `0x80` (`FUTEX_WAIT_PRIVATE`). The call was 305,029631 ms wall and 0,416614 ms CPU. The first recorded receive after call start was at +312,506840 ms, after the call returned, while the supervisor was still recording `downstream_stop`. The session's watchdog trace recorded 127 refreshes and no expiration. This occurrence shows a wait during startup, not a lease expiration proven to have the same cause. See `timing_correlation_run_01.json`.

## Observer revalidation

The directory `../evidence/supervisor_publish_futex_capture/validated_observer_01/` retains the attempts below. The observer obtains entry/exit markers directly through mmap in the zero-only fixture and samples syscall/schedstat. The probe requests a stack only if still inside publish for ≥50 ms. Ptrace can change timing when actually capturing a stack, so a session with a stack capture is diagnostic evidence.

| Check | Result |
| --- | --- |
| Smoke with an intentionally sleeping process | PASS. Observer PID verified by UID, boot, start ticks. The observer reads syscall and `eu-stack` in the child process returns exit 0, showing `clock_nanosleep`. Yama unchanged. The first two smoke attempts had import errors from incorrect paths/venv; logs retained. |
| Initial launch | Setup FAIL. The harness rejected an incorrect partition name and had not started ROS/Gazebo. The next preparation stopped because the runner-creation command lost the output-path variable. Neither counts as a preflight session. |
| Disarmed preflight `run_03` | PASS within zero-only scope. 416/416 publish pairs, all zero, no arm. 96 refreshes, maximum gap 133,023 ms, maximum publish 4,964 ms. No expiry. |
| Diagnostic window `extended` | PASS within zero-only scope. Window 35,009 s, 1.117/1.117 publish pairs, 733 zeros from ROS observer, no arm. 796 receives and 796 refreshes, maximum gap 127,709 ms. Maximum publish 10,961 ms. No expiry, zero wheel targets checked within the window. |
| Native stack of the actual failure phenomenon | NOT CAPTURED. No publish pending beyond 50 ms in the two new sessions. |

The two new sessions use comparable boot and clock, supervisor traces completed, dropped=0. The observer collected 957 and 4.334 samples with sampling time p95 1,858 ms and 2,358 ms. These numbers are sampling-loop costs, not yet measurements of CPU impact on middleware. There is no with/without-observer comparison under the same conditions to attribute exact overhead.

The `/proc/thread/syscall` read errors recorded in old runs 02/03 occurred respectively 261,689 ms and 190,492 ms after the supervisor shutdown marker. New run 03 and extended also encountered one error at teardown, after the marker by 295,258 ms and 245,475 ms. Those errors do not explain the missing stack during the running window. Smoke verified permissions for both observer and stack helper. Independent review in ChatGPT also distinguished the operating mechanism of run 06 from the missing native root cause.

## Decision

Fix runtime only with evidence identifying the wait point or a reproducible mechanism that can be checked before/after. Healthy zero-only sessions help verify measurement. Gate 1 remains closed because the blocked publish that can cause watchdog lease expiration has not been explained and remedied. The 300 ms watchdog and 0,85 s stop criterion apply as before. There were no new production changes in the observer session, and previous regression results are not counted as a rerun. The new diagnostic scripts passed `py_compile` and `bash -n` before execution.

## Diagnosis at the mutex call

The [native probe](native_publish_wait_diagnosis.md) identified the exact test lock and observed two zero-only windows of the actual supervisor. The historical wait was not reproduced. Gate 1 remains BLOCKED.


## Results after Fast DDS and teardown remediation

The latest results supersede the previous Gate 1 decision: 10/10 strict preflight zero-only PASS with supervisor Fast DDS over loopback UDPv4 and fixture closure from the update loop. All historical FAIL results remain unchanged. Motion with the new configuration has not run. See [fix and evidence](fastdds_loopback_remediation.md).
