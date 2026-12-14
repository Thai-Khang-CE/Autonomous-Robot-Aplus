# Stage C-SIM — runtime and motion gate update

**Date:** 2026-12-07
**Branch / HEAD:** feat/gazebo-policy-adapter / 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158
**Decision:** Stage C-SIM remains **BLOCKED** at the measured-motion gate. Do not run PPO, SAC, Nav2 goal navigation or the held-out benchmark.

## Finalized protocol

Retain the existing working protocol: 300 held-out scenarios (100 open, 100 indoor, 100 narrow), 90 validation scenarios, shared IDs across methods; goal radius 0.25 m, hold 1.0 simulation second, timeout 120 simulation seconds. This is an internal protocol selected after a research review; it is not an official acceptance specification approved by the university/capstone. Details and statistical limitations are in the [parameter recommendation](navigation_protocol_rationale.md) and [Stage C status](navigation_execution_status.md).

## No-motion results on the current unique_v3 build

| Run | Result | Evidence |
|---|---|---|
| Default WSL renderer, strict zero-only pre-arm | **PASS**. Supervisor and Gazebo downstream both arm at epoch 0; maximum downstream status age 105.527 ms; 192 final commands, all zero; ground-truth drift and yaw change equal 0. ROS clock has exactly one publisher. Gazebo /lidar gap: median 109.218 ms, p90 166.633 ms, max 241.629 ms. | [Result](../evidence/stage_c_renderer_default_zero_prearm_20261207_02/run_output/result.json), [scan](../evidence/stage_c_renderer_default_zero_prearm_20261207_02/run_output/gazebo_scan_samples.csv), [watchdog](../evidence/stage_c_renderer_default_zero_prearm_20261207_02/run_output/watchdog.jsonl) |
| Default WSL renderer, zero-only with independent abort guard | **PASS**. Separate abort process verified; explicit stop produces watchdog emergency_stop, Gazebo E-stop service returns data: true; no nonzero final command or motion. Maximum downstream status age 105.582 ms. /lidar gap max 285.814 ms in Gazebo and 284.011 ms in ROS. | [Result](../evidence/stage_c_renderer_default_abort_zero_20261207_01/run_output/result.json), [abort events](../evidence/stage_c_renderer_default_abort_zero_20261207_01/run_output/independent_abort_events.jsonl), [watchdog](../evidence/stage_c_renderer_default_abort_zero_20261207_01/run_output/watchdog.jsonl) |

Both runs use the same build/install stage_c_20261207_uniquev3_build01, manifest v3, world hash db9984c81871c3633d7188de162a06162e35dad56f5f9da73222112772923910, WSL boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf, and GALLIUM_DRIVER unset. The default renderer is Mesa llvmpipe, Accelerated: no. Each run is a single session; this is not yet 10/10 qualification.

### Trial invocation error before entering Gazebo

Run directory stage_c_renderer_default_zero_prearm_20261207_01 preserves a Python invocation that stopped before ROS/Gazebo because of ModuleNotFoundError: No module named gz.transport13; that invocation lacked ROS vendor Python paths and created no node, candidate or velocity command. The subsequent zero-only PASS invocation used the complete gz_msgs_vendor and gz_transport_vendor paths.

In run _02, the internal runner returned 0 and exit_code.txt recorded 0; the outer PowerShell/WSL wrapper then reported an error because of a CR character in the exit argument. This was a wrapper error after the runner had recorded PASS, not a Gazebo error. The subsequent abort-guard run used a newline-normalized wrapper and process exit code 0. Raw files for both attempts are preserved separately.

## Renderer and LiDAR cadence

Trace stage_c_d3d12_zero_prearm_20261207_04 failed with scan_stale: ROS scan gap median 265.329 ms, p90 336.387 ms, max 378.696 ms; median local simulation/wall-time ratio approximately 0.188. Scans still advance by 0.05 simulation second per sample, equivalent to 20 Hz in simulation time. This run was recorded under the D3D12 configuration; the launch log also records Gazebo server exit code -11 during cleanup.

The two default llvmpipe runs on the same current build kept /lidar gaps below 300 ms within the measured windows, but the run count is too small and host load/conditions were not randomized. The results suggest that the renderer/runtime profile may affect real-time factor; they **do not prove D3D12 is the sole cause**, and do not explain the historical watchdog expiry of 304.510 ms or publish latency of 318.592 ms. Retain the historical causes as **UNRESOLVED**. See the [D3D12 zero-only trace](../evidence/stage_c_d3d12_zero_prearm_20261207_04/) and [renderer probe](../evidence/stage_c_d3d12_renderer_probe_20261207_01/).

## Bounded moving-stop attempt — FAIL, no stop acceptance yet

After two no-motion gate PASS results, a single Gazebo run used a straight pulse of 0.02 m/s for 0.2 wall seconds, with an independent abort process and the existing limits. No PPO/SAC/Nav2.

- The supervisor published three nonzero /cmd_vel commands: 0.005890, 0.012173 and 0.017566 m/s. The Gazebo watchdog trajectory recorded three wheel_targets_zero=false samples.
- Ground-truth pose changed by at most approximately 0.0000457 m. The runner reported AssertionError('no odometry motion before fault'); it did not establish sufficient pre-stop odometry speed to measure deceleration.
- Trigger monotonic 138200.049808075; the watchdog entered emergency_stop at 138200.708972651, or 0.659165 s after the trigger. The independent Gazebo abort service returned success at 138200.812533992, or 0.762726 s after the trigger. Both times are within 0.85 s but **do not replace a measurement of a moving robot coming to a stop**.
- After the stop, the watchdog reported wheel_targets_zero=true; no continuing nonzero wheel target was observed. No contact was reported.
- observer_counts.odom=429, but raw odometry_samples.csv and exception_stop_observation.json were not written in the failure branch. Therefore odometry velocity/displacement or stopped-state dwell cannot be reported for this run.

This is a **qualification FAIL because insufficient pre-stop motion was observed**, not a stopping PASS. No motion retry followed. Original evidence: [result/failure](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/result.json), [supervisor trace](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/supervisor.jsonl), [watchdog trace](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/watchdog.jsonl), [Gazebo trajectory](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/gazebo_trajectory.csv), [abort events](../evidence/stage_c_renderer_default_motion_stop_20261207_01/run_output/independent_abort_events.jsonl).

Do not increase the pulse duration, run additional scenarios or enable policy navigation after this attempt. The fixture/runner needs review to define a pulse long enough to produce measurable velocity within the approved envelope, while fixing the failure artifact writer to always save odometry and commands. After review/fix, a new safety-gate review is required before any further motion.

## Stage C status

- **PASS:** offline protocol/sample-size rationale; manifest v3 QA; current default-renderer zero-only arm; zero-only independent abort service.
- **FAIL:** bounded moving-stop run did not produce sufficient odometry motion for confirmation.
- **BLOCKED:** B1b/C1 entry for Stage C motion, PPO/SAC/Nav2 policy/navigation; do not run the 300 × 3 benchmark.
- **NOT RUN:** checkpoint loading in the Stage C runtime, goal success, collision/timeout benchmark, PPO/SAC comparison, C3 tuning/retraining and C4 release assessment.
- No .zip/.pt/.pth/.ckpt/.onnx checkpoint was found in ~/robot_aplus_ws; the search found only TensorBoard webfiles.zip. No new checkpoint hash was verified.

The current reference regression remains 326 pytest PASS, two ROS package builds PASS, compileall and git diff --check PASS in the [V3 regression record](../evidence/stage_c_finalization_20261207_01/regression_final_v3.json). Source was not edited in this pass; regression has not been rerun after the new reports/evidence. No commit, push, merge or change to main.

## Git snapshot

The working tree continues to contain uncommitted Stage B1b/Stage C changes and historical evidence. The full snapshot after the update is in [git status](../evidence/stage_c_failure_evidence_fix_20261207_01/git_status_porcelain_v1.txt); tracked diff-stat is in [git diff stat](../evidence/stage_c_failure_evidence_fix_20261207_01/git_diff_stat.txt).


## Addendum — failure-evidence preservation fix (2026-12-07)

Review of the failed bounded stop showed that result.json recorded 429 odometry callbacks, but odometry_samples.csv and exception_stop_observation.json were absent. The runner gated the exception snapshot on the ROS observer thread still being alive and wrapped the full artifact batch in one broad exception handler that suppressed write errors. The available record does not establish which condition caused the missing files, so the measurement gap remains unexplained.

The runner now attempts the exception snapshot whenever an observer exists, records observer-thread liveness, and writes odometry, final-command and watchdog traces independently with exclusive file creation. An existing file is preserved; each write outcome is returned in the failure result. This is an evidence-capture correction only. It does not change pulse limits, command limits, watchdog behavior, or stopping acceptance.

- Focused failure-evidence tests: **3 PASS**.
- Current full pytest: **329 PASS**.
- compileall: **PASS**.
- Fresh ROS build using system Python: **2 packages PASS** (robot_aplus_description, robot_aplus_simulation).
- git diff --check: **PASS**.
- No Gazebo runtime rerun was made after this code change.

The earlier moving-stop result remains **FAIL**. The run produced three nonzero final-command publish calls (0.005890, 0.012173 and 0.017566 m/s) and three nonzero wheel-target samples. Trigger-to-watchdog emergency-stop was 0.659165 s; trigger-to-independent-abort service completion was 0.762726 s. Gazebo pose changed at most 0.00004562 m from the recorded initial pose. The observed assertion was the odometry motion precondition; because the raw odometry series was not persisted in this run, the odometry trace cannot be reconstructed. The stop verifier also requires odometry velocity at or above 0.005 m/s (or angular velocity at or above 0.015 rad/s) in its 150 ms pre-trigger window. The run therefore supplies no measured deceleration or stopped-state dwell acceptance.

The detailed odometry series for that failed run is unavailable; 429 callback count is not a substitute for recorded values. No additional movement or policy navigation was attempted. B1b/C1 remains **BLOCKED**; PPO, SAC, Nav2 goal navigation and the held-out benchmark remain **NOT RUN**. Historical watchdog expiration 304.510 ms and 318.592 ms publish latency remain **UNRESOLVED**.

Verification commands, exact outcomes and the working-tree snapshot are in [failure-evidence remediation evidence](../evidence/stage_c_failure_evidence_fix_20261207_01/).
