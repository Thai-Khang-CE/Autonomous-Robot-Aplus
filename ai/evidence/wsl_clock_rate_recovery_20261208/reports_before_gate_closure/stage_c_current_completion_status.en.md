<!-- English translation; original record unchanged. Source: ai/evidence/wsl_clock_rate_recovery_20261208/reports_before_gate_closure/stage_c_current_completion_status.md; SHA256: f1262f7adc38e35a15e2ba1da1e12c5ced622a3e7dba525f29edae5bdcb30179 -->

# Stage C-SIM — current completion status

## Latest update - WSL clock and qualification remediation, 2026-12-08

**The runtime pre-arm blocker was cleared on the validated profile.** Windows QPC measurements found WSL MONOTONIC running 3.108% slow while Ubuntu timesyncd and Hyper-V implicit synchronization were both active. timesyncd was disabled and Hyper-V retained; clocksource, QoS, executor, and safety limits were unchanged. The final 866.735 s window had a rate error of +102.55 ppm. 10/10 zero-only runs passed on the same source fingerprint, with 1,237 final commands all zero, a maximum lease age of 143.537 ms, and cooperative shutdown/complete traces with no forced kill.

Bounded arcs and the 0.8 s PPO/SAC checks produced real motion and passed their stop checks. The new correlated SAC E-stop stopped in 0.026012/0.053767 s; SAC inference timeout in 0.197447/0.241749 s; and PPO LiDAR loss in 0.289301/0.360209 s (Gazebo/odometry), all below 0.85 s, with no automatic re-arm. Current verification passed 430 pytest tests, 2 ROS package builds, 67 Python compilation checks, and diff-check. The watchdog remains at 300 ms, heartbeat at 250 ms, and stop limit at 0.85 s.

**The PASS scope is startup/bounded integration and the faults actually tested; B1b/Stage C as a whole is not complete.** The goal was not reached; longer runs/benchmarking were NOT RUN in this cycle. New supervisor/command-bridge SIGSTOP-from-nonzero checks passed: 0.311467/0.336671 s and 0.276607/0.337303 s, before the primary E-stop; there was no automatic re-arm. SIGSTOP is not described as SIGKILL termination. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED; their existing FAIL records have not been relabeled. Earlier BLOCKED/PASS decisions below are historical and tied to their run/fingerprint.

[Root configuration analysis, complete results table, limitations, and raw evidence](wsl_clock_rate_remediation.md) · [Auditable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).

## Current update - shutdown and sender timer gap, 2026-12-08

**B1b remained BLOCKED due to the pre-arm runtime issue; shutdown passed 10/10 zero-only runs.** The Stop service was reused from the update thread for the validation model, pidfd was used to wait for server exit, and writer summary was required. All 1,279 final commands in the batch were 0; maximum lease age was 149.276 ms; no forced kill occurred. Full regression passed 430 tests; 2 ROS package builds, py_compile, and diff-check passed. The initial regression setup failure is preserved.

The next PPO run FAILED before arming: watchdog age was 311.737 ms; there was a 314.861 ms interval with no publish call, a 323.198 ms timer gap, and the next publish took only 0.417 ms. All 376 observed final commands were 0 and pose/targets did not change. SAC after the failure was NOT RUN. The no-arm diagnostic with native wait and /proc did not reproduce the delay; no runtime fix was proven. A healthy run is not used to erase the failure. Historical 304.510 ms/318.592 ms/rclpy cases remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures, and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical and do not replace this update.

## Current update - validation handoff and shutdown

**The reliability gate remains BLOCKED.** The native warmup being placed after readiness and the arm-token fsync blocking the heartbeat were identified and fixed. The live-token build passed zero-only checks, and PPO/SAC 0.8 s runs both produced motion and stopped below 0.85 s. However, the new validation-world batch ended at **3 PASS / 1 FAIL / 6 NOT RUN**: Gazebo required SIGKILL and the writer summary was missing; the auditor did not accept the original runtime PASS. Acceptance now rejects this case instead of reporting PASS without evidence.

Current regression after the acceptance fix: **425 pytest PASS**; 2 ROS package builds, py_compile, and diff-check passed. Integration of the new finalization check has not been rerun; there is not yet a 10/10 result on the final validation profile. Cooperative shutdown from the update thread and zero-only verification must be reused before adding motion. [Cause, fix, all PASS/FAIL results, and raw evidence](prearm_handoff_latency_remediation.md). The sections below preserve history by fingerprint; old watchdog/publish/rclpy cases remain UNRESOLVED. There is no new Stage C benchmark.

## Record preceding this update

**Checked:** 2026-12-07
**Branch / HEAD:** feat/gazebo-policy-adapter / 8d421dd0944b6ee0d47b216ff4b2f2617ccaa158
**Decision at this point.** Stage C is incomplete. A Nav2 pilot previously reached its goal, and corrected teardown was verified zero-only. Two earlier PPO/SAC pilots timed out. The benchmark gate remains BLOCKED by insufficient ground-truth navigation evidence and heartbeat stability on the current profile. [Latest evidence](stage_c_nav2_cleanup_and_policy_feedback.md).

## Status snapshot before reverification

At this point, the bounded stopping test had not shown sufficient odometry motion. Detailed results remain below; new runs are recorded in the update sections at the end.

## What is complete

- Offline Stage C protocol and parameter rationale are documented. Working sample-size plan: 300 held-out scenarios (100 open, 100 indoor, 100 narrow) and 90 validation scenarios; 300 is a project planning choice, not a verified formal capstone acceptance requirement.
- Scenario manifest v3 has frozen IDs and prior integrity/geometry validation.
- Offline metric calculations and tests exist.
- Latest current-source regression after the evidence-writer correction: 329 pytest tests PASS, compileall PASS, both ROS packages build PASS, and git diff --check PASS.
- Two strict zero-only default-renderer sessions passed before the bounded motion attempt; one checked the independent abort guard and kept all final commands at zero.

## Blocking result

The bounded 0.02 m/s, 0.2 s pulse did not produce enough observed motion to qualify stopping. The supervisor recorded three nonzero publish calls; the Gazebo watchdog recorded three nonzero wheel-target samples. Maximum Gazebo pose displacement from the recorded initial pose was 0.00004562 m. The runner failed its required pre-stop odometry motion assertion. Watchdog emergency-stop occurred 0.659165 s after the explicit trigger and the separate abort service completed 0.762726 s after it, but those latencies do not prove deceleration from a measured moving state.

The raw odometry CSV and exception-stop snapshot were missing in this run. A runner correction now saves these core artifacts independently on subsequent failures and records whether the observer thread is alive. The helper has three focused unit tests and was included in the 329-test full regression. This improves evidence capture; it does not make the failed motion run pass and has not yet been exercised in a new Gazebo session.

No additional motion was run after this failure. The exact low-displacement mechanism is not confirmed. The historical 304.510 ms watchdog expiry and 318.592 ms publisher-latency event also remain **UNRESOLVED**.

## Stage C work packages

| Work package | Status |
|---|---|
| C0 offline protocol, metrics, scenario manifest | **PARTIAL PASS** — protocol/manifest/metrics are prepared; formal approval, verified checkpoint hashes, complete episode evidence pipeline and runtime readiness remain open |
| B1b/C1 policy and controlled-motion qualification | **BLOCKED** — current moving-stop evidence does not meet the odometry/ground-truth acceptance precondition |
| C2 Nav2/PPO/SAC held-out benchmark | **NOT RUN** |
| C3 analysis/optimization/retraining | **NOT RUN** |
| C4 simulation release assessment | **NOT RUN** |

No policy checkpoint was found in the searched workspace paths; no Stage C checkpoint identity has been verified. No goal was reached in a Stage C episode. The 300 × 3 benchmark has not started; no success, collision, timeout or SPL rate is available.

## Exact scope and limits

- Gazebo only; no physical hardware.
- No training, tuning, push, merge, main or Overleaf change.
- The watchdog 300 ms and emergency-stop 0.85 s acceptance values were unchanged.
- No local commit was created.
- The dirty working tree, including earlier user changes and historical evidence, remains preserved.

The motion gate must be reviewed before any further motion attempt. Passing offline tests or zero-only readiness does not satisfy that gate.

## Reverification update dated 2026-12-07

PPO/SAC seed 0 checkpoints were located and reverified, including CPU replay. Pre-arm zero-only and independent abort PASSED. The next moving-stop trial had odometry 0.01422 m/s before the trigger; offline verification found stopping onset within 0.081 s, but it **FAILED** because the supervisor published a nonzero command about 7.947 ms after the trigger, before processing the stop callback. This result supersedes the earlier blocker description. B1b/C1 remains **BLOCKED** and C2–C4 remain **NOT RUN**. [Results and trace](stage_c_stop_trigger_ordering.md).

## Stop verification and pilot update

Three deadline-stop tests PASSED in the same validation world, covering straight motion and combined turning in both directions. The short-goal Nav2 pilot configuration FAILED its zero-only gate because LiDAR/TF were stale and the abort heartbeat was interrupted. No goal or motion command was issued during the two pilot checks. The pilot, Stage C PPO/SAC closed-loop and benchmark remain NOT RUN. [New results and limits](stage_c_scheduled_stop_verification.md).

## Nav2 runtime update

AMCL/Nav2 checks and Gazebo topic metadata now use direct APIs. The 2-thread llvmpipe configuration confirmed unique command ownership and zero-only arm, then FAILED with a 500 ms native LiDAR gap. The pilot gate remains BLOCKED; no goal was sent. [Verification report and distinguished causes](stage_c_nav2_runtime_stability.md).

## Nav2 goal-reaching pilot update

Nav2 completed a Gazebo pilot with a 0.60 m goal, reaching 0.2436 m ground-truth distance with a 1.012 s dwell. Test configuration: composed Nav2, a 2 ms world copy, 30 Hz LiDAR, native abort and limits 0.02 m/s / ±0.04 rad/s. Container cleanup still produced SIGSEGV, including when only the launch owner received the signal. Benchmark formalization, PPO/SAC piloting and held-out benchmarking have not run. [Run details and limits](stage_c_nav2_composed_pilot.md).

## Teardown and PPO/SAC pilot update — 2026-12-07

Nav2 teardown on the pilot configuration PASSED zero-only twice after applying the Jazzy lifecycle-manager patch and retaining behavior libraries for the container lifetime. The main-source run confirmed container exit code 0 and all 427 final commands zero. In earlier records, PPO and SAC moved and stopped at the 120 s simulation timeout; neither reached its goal. PPO stopped in the odometry goal region although ground truth remained 0.521 m away. The supervisor rejected SAC scan `+Inf` because its no-return configuration differed from the worker; configuration was aligned and replay verified. This round ran zero-only. The benchmark gate remains BLOCKED pending accurate ground-truth pilot verification and multi-session heartbeat stability. [Report and raw evidence](stage_c_nav2_cleanup_and_policy_feedback.md).

## B1b update — arm race and integration gate (2026-12-07)

The SAC pre-arm failure cause was identified: the supervisor forwarded a nonzero candidate while the watchdog was still zero_only; the watchdog latched invalid_command and refused downstream arm. The supervisor now drops candidates while waiting for fresh leased status with zero wheel targets and matching boot/PID/epoch/process identity. All 350 pytest tests, both ROS package builds, compileall, py_compile and diff-check PASS.

The post-fix zero-only integration stopped before arm because the verifier did not receive E-stop service acknowledgement. All 11 final commands were zero, with 84 receive/refresh events, watchdog zero_only and no arm or motion. This result does not verify the new handshake; B1b motion remains **BLOCKED**, SAC/PPO remain **NOT RUN**. Historical watchdog 304.510 ms and publish 318.592 ms causes remain **UNRESOLVED**. Arm-race report: supervisor_downstream_arm_race.md.

## Update dated 2026-12-08 — native E-stop probe and candidate boundary

The native read-only readiness probe passed a subscription fixture and Gazebo zero-only integration; explicit arm/lease acknowledgement was observed. A candidate created before ACK but arriving after ACK was reproduced as regression FAIL and corrected; 370 tests PASS. Three zero-only sessions with different objectives PASSED without motion. Historical timing remains UNRESOLVED, and B1b motion acceptance is incomplete. Details and raw evidence: [estop_probe_recovery.md](estop_probe_recovery.md).

## Update dated 2026-12-08 — zero-only, moving-stop and SAC window

After readiness-probe/candidate-cutoff correction, zero-only qualification PASSED 10/10 (all 1080 final commands zero; maximum lease age 156.532 ms). Synthetic forward and combined ±0.04 rad/s arcs showed measured motion and Gazebo/odometry stopping within limits. Bounded SAC 0.5 s **did not meet the motion precondition**: arm CLI took 642.668 ms while the 500 ms deadline started before arm; fresh lease ACK arrived late, so the supervisor held zero and stopped. The worker produced nonzero candidates, but all 569 final `/cmd_vel` commands were zero; the watchdog latched emergency_stop/zero wheel targets and pose was unchanged. SAC was not retried. B1b remains **BLOCKED** because actual SAC motion on the final integration is unverified. Offline Stage C C0 remains PARTIAL PASS; PPO/SAC goal episodes and held-out benchmark are NOT RUN. Historical timing/rclpy causes remain UNRESOLVED. Details: [SAC window report](sac_bounded_window_analysis_2026-12-08.md); raw data under `../evidence/estop_probe_diagnosis_20261208_01/`.
