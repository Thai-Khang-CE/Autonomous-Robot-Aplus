<!-- English translation; original record unchanged. Source: ai/evidence/wsl_clock_rate_recovery_20261208/old_prearm_reliability_decision.md; SHA256: 0351773168868b3630528f5c3bb73495c8fd646140e04f4ffc7c5d0032c1833c -->

# B87–B92: pre-arm reliability decision

## FAIL / BLOCKED

The 10/10 strict zero-only condition is unmet: latest result 9/10, with expiration at 304.510 ms against the 300 ms watchdog limit. The watchdog failed closed with zero wheel targets. The historical rclpy RuntimeError remains unexplained.

| Item | Result |
|---|---|
| Working tree and historical failures preserved | PASS |
| Partial expiration/stop-event timeline | PASS; trigger/refresh not correlated |
| Separate ROS publication from downstream delivery | FAIL / trace absent |
| Owner snapshots | PASS at snapshots; continuity unproven |
| 10 new preflights after instrumentation/correction | NOT RUN; stopped at mandatory failure |
| 300 ms watchdog / 0.85 s stop threshold | PASS: unchanged |
| Pytest | NOT RUN: the venv lacked pytest and system Python lacked gymnasium at that point |
| ROS build | IN PROGRESS/UNVERIFIED: CMake discovery blocked in WSL p9_client_rpc for over 1 minute; no exit code |
| git diff --check | PASS after sender instrumentation |
| Actual ROS/Gazebo trace smoke | NOT RUN; writer unit smoke only |
| PPO/SAC, nonzero, training, benchmark | NOT RUN |

Reopen Gate 1 only after correlated nonblocking traces identify the stage missing refresh and 10/10 independent strict zero-only runs PASS with unchanged limits. Keep the subscription RuntimeError separately unresolved until reproduced and identified.

## B87 update after environment recovery and tracing

One instrumented strict zero-only run (`instrumentation_zero_4`) PASSED: 0 expirations, maximum command age 103.420 ms, 0 trace drops, 0 sequence gaps and matching supervisor/Gazebo boot ID. Historical 9/10 and the 304.510 ms expiration are retained. No root-cause correction is established, so **9 additional runs are not executed**, and Gate 1 remains BLOCKED. The trace separates supervisor publication cadence from aggregate Gazebo receipt cadence, but bridge events remain unobserved and no ID travels through the payload.

Final checks: 149 pytest PASS; 2 ROS packages build PASS; py_compile PASS; git diff --check PASS. No PPO/SAC or nonzero command.

### Final summary

The final two instrumented strict zero-only runs (`instrumentation_zero_4`, `instrumentation_zero_5`) returned PASS; neither records expiration and every recorded command CSV is zero. Run 4 has complete supervisor publish call/return records, 93/93 watchdog receive-refresh, 0 drop/gap and maximum receiver gap 103.419 ms. Run 5 confirms stop ID `preflight-523` but misses one supervisor publish return at shutdown. Instrumentation runs 1–3 have missing/dropped traces or Gazebo destructor aborts and are not verification PASS. There is no 10/10 or root fix; the historical 304.510 ms blocker remains unexplained.

Latest regression: **149 pytest PASS** (using the ROS Python path and existing audit venv), **2 ROS package build PASS**, `py_compile PASS`, `git diff --check PASS`. See `ai/evidence/subscription_recovery/pytest_b87_final.log`, `colcon_b87_final.log`, `instrumentation_zero_4/` and `instrumentation_zero_5/`.

### Decision after direct bridge observation

**Gate 1 BLOCKED.** Task D PASSED with probe_lifecycle. Task E PASSED one independent strict zero-only run, stop preflight-2430, with one ROS owner and one Gazebo publisher on each route at the snapshots. No expiration occurred in this run. Historical 304.510 ms FAIL and rclpy error remain UNRESOLVED. Limits 300 ms and 0.85 s remain active. Moving-stop deadline was not tested in zero-only. No command-path fix based on a demonstrated cause exists. Post-fix 10-run qualification, motion and SAC/PPO are NOT RUN.

Current regression PASS includes 149 pytest tests, robot_aplus_description and robot_aplus_simulation builds, py_compile and git diff --check. Commands, exit codes, Git status, diff stat, failure evidence and individual outcomes are in ai/evidence/subscription_recovery/bridge_delivery. The diagnostic overlay is built outside the project checkout. The working tree still contains many uncommitted changes/evidence from earlier rounds.

## Startup/pre-arm qualification update

The newer strict_1 run in ai/evidence/startup_readiness FAILed before arm at command age 300,506 ms. The supervisor rejected the sole arm request because downstream state had expired. Publish sequence 5 had a call-to-return interval of 318,592 ms; bridge callback interval was 365,655 ms. The batch stopped at run 1. Six new tests corrected stale-source watchdog readiness; all 155 pytest and two ROS package builds PASSed. Gate 1 remains BLOCKED. Historical 304,510 ms remains UNRESOLVED. See command_startup_readiness.md and prearm_reliability_qualification.md to distinguish the readiness correction, the new runtime failure, and checks not yet run.

## Qualification and lifecycle update

A new zero-only attempt at ai/evidence/prearm_qualification_finalized stopped at run_02: run_01 fully PASSed, run_02 FAILed lifecycle/evidence, run_03–10 NOT RUN. Maximum lease age run_01 114,420 ms, run_02 140,857 ms; no expiry recorded; no nonzero commands. Run_02 launch returned 2, a Gazebo orphan remained, and the watchdog summary was missing, so Gate 1 is BLOCKED. This is not classified as watchdog failure during the armed window. Historical expiration 304,510 ms and publish latency 318,592 ms remain UNRESOLVED. See evidence_finalization_verification.md. After the failure, the cleanup helper was fixed offline to wait for the full active process group; 161 pytest and two ROS builds PASSed, py_compile/diff-check PASS. Integration was not rerun after the fix; no commit or motion occurred.
