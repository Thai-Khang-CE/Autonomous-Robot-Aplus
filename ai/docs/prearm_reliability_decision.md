# B87–B92: pre-arm reliability decision

**New status 2026-12-08:** the WSL clock-rate conflict has been measured/fixed;10/10 strict zero-only and bounded PPO/SAC/fault/fallback PASS on the explicitly recorded profiles. Historical304.510ms/318.592ms/rclpy root causes remain UNRESOLVED. [Current report and limitations](wsl_clock_rate_remediation.md). The decisions below are the history of the investigation and are not relabeled by the new PASS.


## FAIL / BLOCKED

The 10/10 strict zero-only condition has not been met: the latest result is 9/10, with expiration at 304.510 ms against the watchdog limit of 300 ms. The watchdog failed closed and maintained zero wheel targets. The historical rclpy RuntimeError remains unexplained.

| Item | Result |
|---|---|
| Preservation of the working tree and historical failures | PASS |
| Partial expiration and stop event timeline | PASS; trigger/refresh not yet correlated |
| Distinguishing ROS publish from downstream delivery | FAIL / no trace yet |
| Owner snapshots | PASS at the snapshot; continuity not proven |
| 10 new preflights after instrumentation/correction | NOT RUN; stopped under mandatory failure |
| 300 ms watchdog / 0.85 s stop threshold | PASS: unchanged |
| Pytest | NOT RUN: current venv has no pytest; system Python lacks gymnasium |
| ROS build | IN PROGRESS/UNVERIFIED: CMake discovery hung in WSL p9_client_rpc for more than 1 minute; no exit code yet |
| git diff --check | PASS after sender instrumentation |
| Actual ROS/Gazebo trace smoke | NOT RUN; writer unit smoke only |
| PPO/SAC, nonzero, training, benchmark | NOT RUN |

Reopen Gate 1 only after a nonblocking correlated trace identifies the segment losing refresh and 10/10 independent strict zero-only runs PASS, without changing limits. Keep the unresolved subscription RuntimeError separate until it is reproduced and identified.



## B87 update after environment and trace recovery

One instrumented strict zero-only run (`instrumentation_zero_4`) PASS: 0 expiration, max command age 103.420 ms, 0 trace drops, 0 sequence gaps, same boot ID between supervisor/Gazebo. Historical 9/10 and 304.510 ms expiration remain unchanged. No root-cause correction has been established; therefore **do not run another 9 runs** and Gate 1 remains BLOCKED. The trace can distinguish supervisor publish cadence from aggregate Gazebo receipt cadence but the bridge event remains unobserved, and there is no ID carried through the payload.

Final checks: 149 pytest PASS; 2 ROS packages build PASS; py_compile PASS; git diff --check PASS. No PPO/SAC or nonzero command.

### Final summary

The final two instrumented strict zero-only runs (`instrumentation_zero_4`, `instrumentation_zero_5`) returned PASS; neither recorded expiration and every recorded command CSV entry was zero. Run 4 had complete supervisor publish call/return, 93/93 watchdog receive-refresh, 0 drop/gap, max receiver gap 103.419 ms. Run 5 confirmed stop ID `preflight-523`, but lacked one supervisor publish-return at shutdown. Instrumentation runs 1–3 had missing/dropped trace or Gazebo destructor abort and do not count as verification PASS. 10/10 was not achieved and there was no root fix; the historical 304.510 ms blocker remains unexplained.

Latest regression results: **149 pytest PASS** (command with ROS Python path and existing audit venv), **2 ROS package build PASS**, `py_compile PASS`, `git diff --check PASS`. See `ai/evidence/subscription_recovery/pytest_b87_final.log`, `colcon_b87_final.log`, `instrumentation_zero_4/` and `instrumentation_zero_5/`.

### Decision after direct bridge observation

**Gate 1 BLOCKED.** Task D PASS with probe_lifecycle. Task E PASS in one independent strict zero-only run, stop preflight-2430, one ROS owner and one Gazebo publisher on each branch at the snapshots. No expiration in this run. Historical FAIL at 304,510 ms and the historical rclpy error remain UNRESOLVED. The 300 ms and 0,85 s limits are in force. The stop deadline during motion was not tested in the zero-only run. No command-path fix based on a proven cause has been made. The sequence of 10 runs after a fix, motion checks and SAC/PPO are all NOT RUN.

Current regression PASS includes 149 pytest, build robot_aplus_description and robot_aplus_simulation, py_compile and git diff --check. Commands, exit codes, Git status, diff stat, failure evidence and per-run results are in ai/evidence/subscription_recovery/bridge_delivery. The diagnostic overlay was built outside the project checkout. The working tree still contains many changes and uncommitted evidence from earlier runs.

## Startup/pre-arm qualification update

New run strict_1 in ai/evidence/startup_readiness FAIL at command age 300,506 ms before arm. The supervisor rejected the sole arm request because downstream had expired. Publish sequence 5 had a call-to-return interval of 318,592 ms, bridge callback interval 365,655 ms. The sequence stopped at run 1. Six new tests correct stale-source watchdog readiness, all 155 pytest and two ROS package builds PASS. Gate 1 remains BLOCKED. The historical 304,510 ms error remains UNRESOLVED. See command_startup_readiness.md and prearm_reliability_qualification.md to distinguish the readiness correction, new runtime failure and checks not run.


## Qualification and lifecycle update

The new zero-only attempt in ai/evidence/prearm_qualification_finalized stopped at run_02: run_01 fully PASS, run_02 FAIL lifecycle/evidence, run_03–10 NOT RUN. Lease max run_01 114,420 ms, run_02 140,857 ms, no expiration recorded; no nonzero. Run_02 launch return 2, Gazebo orphan and missing watchdog summary leave Gate 1 BLOCKED. This is not considered a watchdog failure in the armed window. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. See evidence_finalization_verification.md. After the failure, helper cleanup was fixed offline to wait for the entire active process group; 161 pytest and two ROS builds PASS, py_compile/diff check PASS. No integration rerun after the fix, no commit or motion.
