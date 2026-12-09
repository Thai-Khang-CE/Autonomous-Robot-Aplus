> **Status updated 2026-12-08:** B1b bounded safety has PASS evidence; PPO/SAC pilots of 5/15/45 seconds at 0.07 m/s and ±0.15 rad/s all moved toward the goal and stopped safely, but did not reach it. The longer SAC episode FAILED with `scan_stale` while armed; motion expansion was stopped. The observer timestamp race was reproduced and separately fixed; the 120 s zero-only run passed after the fix. The no-motion 2 ms physics configuration is being checked for sensor headroom. Stage C is not complete and the held-out benchmark has not run. The 2026-12-07 statuses below are historical. See the [current pilot](navigation_policy_pilot_results.md), [observer race](observer_freshness_race_analysis.md), and [v4 snapshot](navigation_runtime_freeze.md).

# Stage C-SIM - Execution Status and Current Decision

**Current decision as of 2026-12-08:** the integration/startup blocker has been cleared through 22 evidence-backed checks; 10/10 zero-only runs, bounded PPO/SAC/fault checks, and supervisor/bridge SIGSTOP and SIGKILL checks all passed within their stated scope. [Current gate status and raw evidence](policy_integration_gate_status.md). Full goal navigation/Stage C is not complete; the statuses and failures below are historical and have not been relabeled.


## Latest update - WSL clock and qualification remediation, 2026-12-08

**The runtime pre-arm blocker was cleared on the validated profile.** Windows QPC measurements found WSL MONOTONIC running 3.108% slow while Ubuntu timesyncd and Hyper-V implicit synchronization were both active. timesyncd was disabled and Hyper-V retained; clocksource, QoS, executor, and safety limits were unchanged. The final 866.735 s window had a rate error of +102.55 ppm. 10/10 zero-only runs passed on the same source fingerprint, with 1237 final commands all zero, a maximum lease age of 143.537 ms, and cooperative shutdown/complete traces with no forced kill.

Bounded arcs and the 0.8 s PPO/SAC checks produced real motion and passed their stop checks. The new correlated SAC E-stop stopped in 0.026012/0.053767 s; SAC inference timeout in 0.197447/0.241749 s; and PPO LiDAR loss in 0.289301/0.360209 s (Gazebo/odometry), all below 0.85 s, with no automatic re-arm. Current verification passed 430 pytest tests, 2 ROS package builds, 67 Python compilation checks, and diff-check. The watchdog remains at 300 ms, heartbeat at 250 ms, and stop limit at 0.85 s.

**The PASS scope is startup/bounded integration and the faults actually tested; B1b/Stage C as a whole is not complete.** The goal was not reached; longer runs/benchmarking were NOT RUN in this cycle. New supervisor/command-bridge SIGSTOP-from-nonzero checks passed: 0.311467/0.336671 s and 0.276607/0.337303 s, before the primary E-stop; there was no automatic re-arm. SIGSTOP is not described as SIGKILL termination. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED; their existing FAIL records have not been relabeled. Earlier BLOCKED/PASS decisions below are historical and tied to their run/fingerprint.

[Root configuration analysis, complete results table, limitations, and raw evidence](wsl_clock_rate_remediation.md) · [Auditable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Current update - shutdown and sender timer gap, 2026-12-08

**B1b remained BLOCKED due to the pre-arm runtime issue; shutdown passed 10/10 zero-only runs.** The Stop service was reused from the update thread for the validation model, pidfd was used to wait for server exit, and writer summary was required. All 1279 final commands in the batch were zero; maximum lease age was 149.276 ms; no forced kill occurred. Full regression passed 430 tests; 2 ROS package builds, py_compile, and diff-check passed. The initial regression setup failure is preserved.

The next PPO run FAILED before arming: watchdog age was 311.737 ms; there was a 314.861 ms interval with no publish call, a 323.198 ms timer gap, and the next publish took only 0.417 ms. All 376 observed final commands were zero and pose/targets did not change. SAC after the failure was NOT RUN. The no-arm diagnostic with native wait and `/proc` did not reproduce the delay; no runtime fix was proven. A healthy run is not used to erase the failure. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures, and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical and do not replace this update.


## Current update - validation handoff and shutdown

**The reliability gate remains BLOCKED.** The native warmup being placed after readiness and the arm-token fsync blocking the heartbeat were identified and fixed. The live-token build passed zero-only checks, and PPO/SAC 0.8 s runs both produced motion and stopped below 0.85 s. However, the new validation-world batch ended at **3 PASS / 1 FAIL / 6 NOT RUN**: Gazebo required SIGKILL and the writer summary was missing; the auditor did not accept the original runtime PASS. Acceptance now rejects this case instead of reporting PASS without evidence.

Current regression after the acceptance fix: **425 pytest PASS**; 2 ROS package builds, py_compile, and diff-check passed. Integration of the new finalization check has not been rerun; there is not yet a 10/10 result on the final validation profile. Cooperative shutdown from the update thread and zero-only verification must be reused before adding motion. [Cause, fix, all PASS/FAIL results, and raw evidence](prearm_handoff_latency_remediation.md). The sections below preserve history by fingerprint; old watchdog/publish/rclpy cases remain UNRESOLVED. There is no new Stage C benchmark.

## Record before this update


**Updated:** 2026-12-07
**Conclusion:** Stage C is not complete. Protocol preparation and the offline scenario set have progressed; the navigation benchmark remains BLOCKED by readiness/sensor freshness in the current Gazebo configuration. PPO/SAC/Nav2 goal navigation and benchmarking were not run in this update.

## Frozen benchmark size

The working protocol requested by the user uses:

- **300 test scenario held-out:** 100 open, 100 indoor, 100 narrow.
- **90 validation scenarios:** 30 per category; used only for development/tuning and excluded from test metrics.
- Use the same test scenario IDs for Nav2, PPO, and SAC.
- First evaluate one existing PPO checkpoint and one existing SAC checkpoint using deterministic inference; record SHA-256.
- Baseline evaluation runs each scenario/method once. Broader algorithm comparison would require 5 training seeds per algorithm; this is an optional follow-up, not a reason to train now.
- Goal tolerance 0.25 m; hold within the goal for 1.0 simulation s with velocity below the existing thresholds; timeout at 120 simulation s.
- Keep the watchdog at 300 ms and stop acceptance at 0.85 s. Report wall time and simulation time separately.

A 300-scenario workload is a balanced capstone choice, not a universal sample-size standard. At p near 0.8, a two-sided 95% Wilson interval for 300 independent episodes has an approximate half-width of 4.5 percentage points; with n=100 per category it is about 7.8 points. Episodes here are nested within worlds/layouts, so those intervals must not be interpreted as an independence guarantee. Comparisons will resample by world_sha256 and stratify by category; with only 10 test worlds per category, subgroup/generalization conclusions remain limited.

A referenced mobile-robot evaluation study uses 5 training seeds × 10 evaluation trials/condition across four Gazebo worlds, but does not propose a universal N; ROSNavBench also emphasizes repeated trials and multiple metrics without setting a standard sample count. RLiable calls for interval estimates, score distributions, and bootstrap methods in deep RL. Therefore 300 test scenarios are a reasonable Aplus budget choice, not an industry standard or sufficient evidence for every claim:
- [A Learning Framework for Robust Navigation of Mobile Robots Under Partial Observability, Robotics 2026](https://www.mdpi.com/2218-6581/15/7/125)
- [ROSNavBench, Robotics 2026](https://www.mdpi.com/2218-6581/15/10/186)
- [Deep Reinforcement Learning at the Edge of the Statistical Precipice, NeurIPS 2021](https://arxiv.org/abs/2108.13264)
- [How Many Random Seeds? Statistical Power Analysis in Deep RL](https://arxiv.org/abs/1806.08295)

The capstone official acceptance specification has not yet been verified. The roadmap target of 80% SR is treated as an estimate to report with a CI, not as a requirement that the 95% lower bound be ≥80%.

## Manifest quality

QA before any episode/tuning found that the old manifest had only 24 unique world geometries for 30 test layouts: open 10/10, indoor 8/10, narrow 6/10. No test episode or validation tuning had run on the old manifest. This change is a static diversity check, not scenario selection based on policy performance.

The generator now rejects layouts with duplicate hashes within each split/category and records resolvable world paths. Manifest v3 is now frozen; v1 was replaced due to duplicate geometry, and v2 due to world paths that did not resolve from package-share. No tuning/episode ran on the superseded versions:

- [Manifest v3](../configs/stage_c/scenario_manifest.unique_v3.yaml)
- [Protocol and SHA-256](../configs/stage_c/experiment_protocol.yaml)
- [Freeze receipt v3](../evidence/stage_c_finalization_20261207_01/freeze_receipt_v3.json)
- [Manifest v3 QA, map hashes, and route feasibility](../evidence/stage_c_finalization_20261207_01/scenario_manifest_unique_v3_validation.json)
- [Gazebo SDF validation v3](../evidence/stage_c_finalization_20261207_01/sdf_validation_v3.json), [installed package path check](../evidence/stage_c_finalization_20261207_01/installed_package_path_validation_v3.json), [freeze integrity](../evidence/stage_c_finalization_20261207_01/frozen_manifest_integrity_v3.json)

Recorded QA results: 300 test + 90 validation scenarios, 30/30 unique test-world hashes (10/category), 9/9 unique validation hashes (3/category), unique scenario IDs/seeds, every map/world hash and route reference verified, 39/39 SDF parses PASS, and 39/39 world/map paths resolve from the built package. Held-out motion/tuning runs: 0. Older manifests and their evidence are preserved and were not overwritten.

## Safety gate and latest simulation results

B1b previously had a limited PASS on an isolated fixture, including the stop/policy smoke tests recorded in the [completion review](policy_integration_completion_review.md). That PASS does not automatically open Stage C.

In the configuration currently used to prepare Stage C, the Gazebo /lidar source runs at 20 Hz simulation time, but measured scan-source wall gaps had a 271 ms median and a 393 ms maximum; measured ROS-to-Gazebo scan-bridge lag was at most 2.232 ms. Thus, at times, data exceeded the 300 ms freshness limit at the Gazebo source itself. Both a 40 Hz configuration and a 2 ms physics-step candidate encountered simulator_stalled; neither may be used to loosen the watchdog or continue motion:
- [20 Hz direct-source trace](../evidence/stage_c_d3d12_zero_sensor_trace_20261207_01)
- [40 Hz candidate failure](../evidence/stage_c_d3d12_zero_lidar40_20261207_01)
- [2 ms physics candidate failure](../evidence/stage_c_d3d12_zero_physics2ms_20261207_01)
- [Zero-only stale-scan run](../evidence/stage_c_d3d12_zero_prearm_20261207_04)
- [Motion-stop observation failure, no goal navigation](../evidence/stage_c_d3d12_motion_stop_20261207_06)

The stop test had millimeter-scale displacement, but the verifier did not collect a full 0.20 simulation-second stopped-state dwell before observation ended. This is incomplete evidence, not a stop PASS; the runner was changed to wait longer in wall time, but there has not been a post-change passing verification. No new PPO/SAC goal navigation or benchmark result exists. The Stage C motion gate is therefore **BLOCKED**. No nonzero commands were produced in zero-only runs; the fixture stop test was a prior bounded motion check, not a navigation episode.

## Status by work package

| Work package | Status | Evidence / limits |
|---|---|---|
| C0 Protocol, metrics, and offline scenarios | **PARTIAL PASS** | Metrics protocol is frozen; v3 manifest QA passed; paired world-cluster bootstrap helper and unit tests passed in regression. Checkpoint hashes, end-to-end evidence pipeline, and official spec/approver are still missing. |
| B1b / C1 safety entry and closed-loop pilot | **BLOCKED** | Current sensor-source freshness/stall gate has not passed. No more motion was run. |
| C2 Nav2 vs PPO vs SAC held-out benchmark | **NOT RUN** | Pending C1 and individual episode gates. |
| C3 optimization/retraining | **NOT RUN** | No validation navigation data yet; checkpoints were not trained/tuned. |
| C4 simulation release assessment | **NOT RUN** | No benchmark outcomes. |

## Current offline regression checks

| Check | Result | Evidence |
|---|---|---|
| Full pytest | **PASS - 326 passed**, no test files excluded | [Log](../evidence/stage_c_finalization_20261207_01/pytest_final_v3.log) |
| ROS build | **PASS - 2 packages**, 117 v3 world/map files installed | [Log](../evidence/stage_c_finalization_20261207_01/colcon_build_unique_v3.log) |
| Python compileall | **PASS** | [Summary](../evidence/stage_c_finalization_20261207_01/regression_final_v3.json) |
| git diff --check | **PASS** | [Summary](../evidence/stage_c_finalization_20261207_01/regression_final_v3.json) |
| Gazebo SDF parse | **PASS - 39/39** | [Result](../evidence/stage_c_finalization_20261207_01/sdf_validation_v3.json) |
| Manifest/protocol hashes | **PASS** | [Integrity check](../evidence/stage_c_finalization_20261207_01/frozen_manifest_integrity_v3.json) |

Regression used Ubuntu 24.04.5/WSL2, ROS Jazzy, Gazebo Sim 8.15.0, Python 3.12.3, and pytest 9.2.0. Pytest auto-plugin discovery was disabled in the command; all ai/tests were still collected and run.

Git remains on branch feat/gazebo-policy-adapter, HEAD 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158; the working tree is dirty and there is no new commit. No push/merge/main/Overleaf changes occurred in this update.

## Next checklist

1. Trace and fix simulator update/LiDAR source cadence so scan age stays under 300 ms without loosening the watchdog, physics safety, or stop limit.
2. Rerun no-motion sensor/clock/watchdog qualification on the exact configuration; require fresh synchronized scan, odometry, TF, and downstream status.
3. Rerun strict zero-only pre-arm qualification; stop at the first failure.
4. When those gates pass, rerun bounded moving-stop and verify with odometry + Gazebo pose within 0.85 s; only then run separate Nav2/PPO/SAC pilots under existing authorization.
5. Save checkpoint SHA-256, source/dirty-patch hash, runtime profile, and episode manifest; verify the SDF/map server/plugin/contact runtime.
6. Run the pilot pipeline on validation IDs; test reset, termination, collision labeling, infrastructure failures, stop/abort, and complete traces.
7. Only after the pilot passes, run the frozen test set: 300 IDs × 3 methods = 900 episodes for one Nav2 baseline, one PPO checkpoint, and one SAC checkpoint. Tune only on the 90 validation IDs.
8. Report all attempted episodes, infrastructure failures, SR/CR/TR, SPL coverage, path/time distributions, safety interventions, cluster-aware uncertainty, and limitations.

**No Stage C workaround:** if source freshness/stall has not been fixed and verified, the navigation benchmark remains BLOCKED. Do not claim Stage C or B1b is complete, and do not claim the 80% SR target was achieved.
## Addendum — runtime gate, 2026-12-07

2 strict zero-only runs on the unique_v3 build with the default renderer passed; one run confirmed the independent abort latch through a watchdog emergency-stop event. A later bounded 0.2 s, 0.02 m/s moving-stop attempt then **FAILED** because only three nonzero wheel-target samples were observed and insufficient odometry motion was seen before the trigger. E-stop was recorded 0.659 s after the trigger, but this is not stop acceptance without measured movement and settled dwell. Stage C motion remains **BLOCKED**; no policy/navigation was run. Analysis and evidence: [runtime gate update](navigation_runtime_gate_update.md).


## Addendum — failure-evidence preservation fix (2026-12-07)

Review of the failed bounded stop showed that result.json recorded 429 odometry callbacks, but odometry_samples.csv and exception_stop_observation.json were absent. The runner gated the exception snapshot on the ROS observer thread still being alive and wrapped the full artifact batch in one broad exception handler that suppressed write errors. The available record does not establish which condition caused the missing files, so the measurement gap remains unexplained.

The runner now attempts the exception snapshot whenever an observer exists, records observer-thread liveness, and writes odometry, final-command and watchdog traces independently with exclusive file creation. An existing file is preserved; each write outcome is returned in the failure result. This is an evidence-capture correction only. It does not change pulse limits, command limits, watchdog behavior, or stopping acceptance.

- Focused failure-evidence tests: **3 PASS**.
- Current full pytest: **329 PASS**.
- compileall: **PASS**.
- Fresh ROS build using system Python: **2 packages PASS** (robot_aplus_description, robot_aplus_simulation).
- git diff --check: **PASS**.
- No Gazebo runtime rerun was made after this code change.

The earlier moving-stop result remains **FAIL**. The run produced three nonzero final-command publish calls (0.005890, 0.012173 and 0.017566 m/s) and three nonzero wheel-target samples. Trigger-to-watchdog emergency-stop was 0.659165 s; trigger-to-independent-abort service completion was 0.762726 s. Gazebo pose changed at most 0.00004562 m from the recorded initial pose, below the runner's pre-stop ground-truth motion condition. The stop verifier also requires odometry velocity at or above 0.005 m/s (or angular velocity at or above 0.015 rad/s) in its 150 ms pre-trigger window. The run therefore supplies no measured deceleration or stopped-state dwell acceptance.

The detailed odometry series for that failed run is unavailable; 429 callback count is not a substitute for recorded values. No additional movement or policy navigation was attempted. B1b/C1 remains **BLOCKED**; PPO, SAC, Nav2 goal navigation and the held-out benchmark remain **NOT RUN**. Historical watchdog expiration 304.510 ms and 318.592 ms publish latency remain **UNRESOLVED**.

Verification commands, exact outcomes and the working-tree snapshot are in [failure-evidence remediation evidence](../evidence/stage_c_failure_evidence_fix_20261207_01/).
## Addendum — runtime isolation recheck (2026-12-07)

A no-motion comparison found 20 Hz sensor delivery near schedule in the static sensor-only profile (100 scans, maximum 59.233 ms wall gap) and in the robot-plus-bridge profile (116 matched ROS/Gazebo scans, maximum 104.150 ms; clock gap maximum 224.542 ms). These measurements do not establish the safety gate: the sensor-only profile had a 554.703 ms maximum clock-observer gap and no watchdog, while the robot/bridge profile had no supervisor.

A real supervisor disarmed profile produced only zero final commands and no odometry motion. Its verification result remains INCOMPLETE because the harness counted its own /cmd_vel observer subscription against an expectation of one subscriber. The same publisher GID later resolved to command_safety_supervisor metadata for 11.554 seconds, but the probe did not associate that endpoint with a saved process identity and did not arm. A startup clock gap of about 446 ms occurred between 2 ms and 3 ms simulation timestamps before any arm request; its cause is not identified.

The comparisons do not explain the historical 304.510 ms watchdog expiration or 318.592 ms publish interval. Software rendering alone is not sufficient to explain all earlier gaps, but navigation-load contention and startup scheduling remain unproven hypotheses. No project source or safety threshold was changed. Current full pytest (344 passing progress markers, exit 0), isolated build of 2 ROS packages, compileall, and git diff --check passed; exact logs and status are under [runtime recheck evidence](../evidence/focused_gate_recheck_20261207_02/). Stage C motion remains BLOCKED.

<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Addendum — 2026-12-09, C2/C3/C4

Regression on the current working tree ended with 751 pytest passes, 2 ROS package builds passed, and compileall and diff-check passed. Plan v9 policy evidence: PPO 72.573 simulation s / 4.768755 m / SPL 0.914285; SAC 74.670 simulation s / 4.979496 m / SPL 0.875591. These are only two runs on the same open scenario, not a success-rate estimate.

Nav2 entry was safety-aborted because the source timestamp of a zero command was 316 ms old; the supervisor latched emergency stop. Stop latency within 0.85 s was not demonstrated; cleanup return code -11 remains undiagnosed. There was no episode after this failure. The C2 benchmark is incomplete, C3 optimization has not run, and the C4 release decision is **NO-GO**. Details and hashes are in [C3](navigation_results_analysis_2026-12-09.md) / [C4](simulation_release_assessment_2026-12-09.md).
