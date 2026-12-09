> **Update dated 2026-12-08:** B1b bounded safety has PASS evidence; PPO/SAC pilots of 5/15/45 seconds at 0.07 m/s, ±0.15 rad/s moved toward the goal and stopped safely, without reaching it. A longer SAC episode FAILED `scan_stale` while armed; motion expansion stopped. A separate observer timestamp race was reproduced and corrected; the subsequent zero-only 120 s run PASSED. A no-motion check of the 2 ms physics configuration is underway to improve sensor headroom. Stage C is incomplete and the held-out benchmark has not run at this update. The 2026-12-07 statuses below are historical. See [current pilots](navigation_policy_pilot_results.md), [observer race](observer_freshness_race_analysis.md), and [v4 snapshot](stage_c_runtime_freeze.md).

# Stage C-SIM — current completion status

**Decision dated 2026-12-08:** the integration/startup blocker was cleared within the scope of 22 evidence-backed checks; 10/10 zero-only, bounded PPO/SAC/fault, supervisor/bridge SIGSTOP and SIGKILL checks met their stated scope. [Current gate status and raw evidence](b1b_gate_status.md). Full goal navigation/Stage C is incomplete; the statuses and failures below are historical and are not relabeled.


## Latest update — WSL clock and corrected qualification, 2026-12-08

**The runtime pre-arm blocker was cleared on the qualified profile.** Windows QPC measurement found WSL MONOTONIC 3.108% slow while Ubuntu timesyncd and Hyper-V implicit sync ran together. Timesyncd was disabled; Hyper-V was retained, with no clocksource/QoS/executor/safety-limit change. The final 866.735 s window had rate error +102.55 ppm. 10/10 zero-only PASS on the same source fingerprint, all 1237 final commands zero, maximum lease 143.537 ms; cooperative shutdown and traces complete, no forced kill.

The bounded arc and PPO/SAC 0.8 s trials showed actual motion and PASS stopping. The new correlated SAC E-stop stopped in .026012/.053767 s; SAC inference timeout in .197447/.241749 s; PPO LiDAR loss in .289301/.360209 s (Gazebo/odom), all below .85 s, with no automatic re-arm. Current checks: 430 pytest, 2 ROS package builds, 67 Python compile checks and diff-check PASS. Watchdog 300 ms, heartbeat 250 ms and stop .85 s remain unchanged.

**PASS covers startup/bounded integration and the faults tested; the whole of B1b/Stage C is not complete.** No goal was reached; longer runs/benchmark were NOT RUN in this round. Fresh fallback tests using supervisor/command-bridge SIGSTOP from nonzero motion PASSED in .311467/.336671 s and .276607/.337303 s before the primary E-stop, with no auto re-arm. SIGSTOP must not be called SIGKILL termination. Historical 304.510 ms / 318.592 ms / rclpy causes remain UNRESOLVED; FAIL is not relabeled. Older BLOCKED/PASS decisions below are historical for their run/fingerprint.

[Root configuration analysis, complete results, limits and raw evidence](wsl_clock_rate_remediation.md) · [Auditable summary](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).


## Update — shutdown and sender timer gap, 2026-12-08

**B1b remains BLOCKED by pre-arm runtime; shutdown passed 10/10 zero-only.** Reuse Stop on the update thread for the validation model, pidfd waiting for server exit, and mandatory writer summaries. All 1279 final batch commands were zero, maximum lease 149.276 ms, no forced kill. Full regression 430 PASS, both ROS packages build/py_compile/diff-check PASS; the first regression setup failure is retained.

The next PPO trial FAILED before arm: watchdog 311.737 ms; no publish call for 314.861 ms, timer gap 323.198 ms; the next publish took only 0.417 ms. All 376 observed final commands were zero and pose/targets were unchanged. SAC after this failure was NOT RUN. No-arm native-wait and `/proc` diagnostics did not reproduce the delay; no runtime fix was established, and a healthy run does not erase the failure. Historical 304.510 ms / 318.592 ms / rclpy causes remain UNRESOLVED.

[Lifecycle and 10-run evidence](cooperative_shutdown_verification.md) · [Runtime diagnosis, tooling failures and raw traces](runtime_prearm_stall_analysis.md). Decisions in the sections below are historical by run/fingerprint and do not supersede this update.


## Update — validation handoff and shutdown

**Gate reliability remains BLOCKED.** Native warmup being placed after readiness and arm-token fsync blocking the heartbeat were identified and corrected. The live-token version PASSED zero-only; PPO/SAC 0.8 s trials both moved and stopped within 0.85 s. However, the new validation-world batch stopped at **3 PASS / 1 FAIL / 6 NOT RUN**: Gazebo required SIGKILL and a writer summary was missing; the auditor rejected the original runtime PASS. Acceptance now rejects this case rather than declaring PASS without evidence.

Current regression after the acceptance correction: **425 pytest PASS**, both ROS packages build, py_compile and diff-check PASS. Integration of the new finalization checks has not been rerun; there is no 10/10 qualification on the final validation profile. Reuse cooperative update-thread shutdown and verify zero-only before reopening motion. [Cause, correction, all PASS/FAIL outcomes and raw evidence](prearm_handoff_latency_remediation.md). Sections below preserve fingerprint-specific history; old watchdog/publish/rclpy causes remain UNRESOLVED. There is no new Stage C benchmark.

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

After the readiness-probe/candidate-cutoff correction, zero-only qualification PASSED 10/10 (all 1080 final commands zero; maximum lease age 156.532 ms). Synthetic forward and combined ±0.04 rad/s arcs showed measured motion and Gazebo/odometry stopping within limits. Bounded SAC 0.5 s **did not satisfy the motion precondition**: arm CLI took 642.668 ms while the 500 ms test deadline was measured from before arm; fresh lease ACK arrived late, so the supervisor held zero and stopped. The worker produced nonzero candidates, but all 569 final `/cmd_vel` commands were zero; watchdog emergency_stop/zero wheel targets were latched and pose was unchanged. SAC was not retried. B1b remains **BLOCKED** because actual SAC policy motion on the final integration has not been verified. Offline Stage C C0 remains PARTIAL PASS; PPO/SAC goal episodes and held-out benchmark are NOT RUN. Historical timing/rclpy causes remain UNRESOLVED. Details: [SAC window report](sac_bounded_window_analysis_2026-12-08.md); raw data under `../evidence/estop_probe_diagnosis_20261208_01/`.
<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Addendum — update dated 2026-12-09 (plan v9)

Plan v9 has two verified policy episodes on the same open scenario: PPO and SAC both reached the goal, each method n=1. The subsequent Nav2 attempt was stopped when its command adapter rejected a zero Twist with a source timestamp 316 ms old. The supervisor emergency-stopped; the watchdog recorded no lease expiration, but stop-latency observation was not verified. Nav2 container cleanup return code -11 was unexplained. The Nav2 run is not counted as success and was not retried.

C2 currently has 2/900 accepted policy entries, 1 Nav2 safety-aborted attempt and 897 NOT RUN entries. C3 contains descriptive analysis only; there is insufficient data for tuning or algorithm conclusions. The C4 report for this date decides **NO-GO**; Stage C-SIM/release is incomplete. Formal acceptance specification remains unverified. See [C3 analysis](stage_c_c3_partial_analysis_2026-12-09.md), [C4 release assessment](stage_c_c4_release_assessment_2026-12-09.md) and raw Nav2 evidence under evidence plan 09.



## Addendum — subsequent offline diagnosis, 2026-12-09

The installed velocity smoother was checked with zero-only inputs on a diagnostic topic: 6 outputs retained the source stamp, maximum age 278.8 ms, process exit 0. Retaining the input stamp explains repeated stamps, but there are insufficient timestamps to decompose the full Nav2 attempt's 316 ms age.

The benchmark environment omitted a previously qualified lifecycle overlay. An actuator-free A/B fixture reproduced stock lifecycle container -11 while the patched overlay exited cleanly. This is environment and minimal-fixture evidence; the ended full Nav2 PID's library mapping has not been verified, nor has the entire full-stack -11 issue been declared fixed.

Details and raw evidence: [Nav2 diagnosis](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md). No new Gazebo motion ran. C4 remains NO-GO and the overall Stage C goal remains active.


## Addendum — full-stack zero-only after dependency guard, 2026-12-09

A lifecycle dependency guard was added to the benchmark runner: the stock library is rejected and actual overlay loader mapping/hash must match the qualification receipt. The Gazebo zero-only session with the correct overlay **PASSED**: 429 zero final commands, 0 watchdog expirations, ground-truth drift 0, explicit arm/stop accepted, Nav2 container exit 0 and no remaining live cleanup processes. No goal/policy/motion and no moving-stop measurement.

Current regression: **760 pytest PASS**, 2 ROS packages build PASS, compileall/diff-check PASS. The first failure caused by a missing workspace overlay is retained with raw logs. Plan v9 is not resumed because current source/config changed. Nav2's 316 ms navigation source-command age is not fully localized; C2 motion remains BLOCKED and C4 remains NO-GO. See [updated diagnosis](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md), raw evidence `ai/evidence/nav2_stale_stamp_diagnosis_20261209/`.


## Addendum — delivery margin and integer-time fix, 2026-12-09

A Nav2 candidate was verified that only reduces upstream velocity_timeout from 0.3 to 0.2 simulation seconds. Consumer source-age limit 0.3 sim s, watchdog 0.3 wall s and stop limit 0.85 wall s remain unchanged. Injected-delay zero-only A/B tests confirm greater margin but do not establish the historical 316 ms command-age root cause.

The candidate passed zero-only, arc moving-stop and Nav2 validation pilots of 5/15/60 wall seconds. These pilots showed real motion, 0 command rejects, container exit 0 and stopping within 0.85 s. No goal was reached. They are excluded from held-out metrics.

The subsequent full validation episode FAILED the verifier although the native watchdog ran exactly 120000000000 ns. The new cause was identified: float 7.948 + 120.0 is slightly greater than 127.948. Integer-nanosecond comparison now replaces it; tests cover deadline -1/0/+1 ns. Offline replay confirms timeout and stop times 0.020883/0.020977 s (Gazebo/odom); the raw run remains FAIL.

Regression after the fix: **766 pytest PASS**, compileall/diff-check PASS, exit 0. Both ROS packages built PASS before the Python-only boundary fix; C++/launch source is unchanged. Post-boundary-fix runtime was NOT RUN in this round; retain gate review/requalification before held-out execution. **C4 remains NO-GO and the Stage C goal remains active.**

[Full report and raw paths](nav2_delivery_margin_verification_2026-12-09.md). No commit/push/merge/main/Overleaf changes in this round.


## Addendum — terminal command window, 2026-12-09

The native 120 s timeout exposed a new race: the supervisor actually published nonzero 617215 ns after the terminal event in the failed validation run. Downstream still latched zero. The correction under qualification uses local cutoff native_arm+119 s, explicit ACK/confirm before motion and the final 1 s for zero; hard 120 s / 300 ms / 0.85 s remain unchanged. A new freeze applied uniformly to Nav2/PPO/SAC is required before the next benchmark.

819 tests PASS, compileall/diff-check 0; 2 ROS packages build 0. The first zero-only runtime FAILED scan_stale at sim 19.345 s; final commands were all zero, with no motion or watchdog expiry, cleanup 0. Cutoff was not reached, so runtime guard verification through deadline is NOT RUN; no automatic retry. C2 contains only the historical accepted entries already recorded, with no new benchmark sample. C3 is partial; C4 remains NO-GO and the Stage C goal remains active. [Details and raw paths](terminal_command_window_verification.md).


## Addendum — source checkpoint before the user-requested push, 2026-12-09

The 2 ms disarmed profile provided greater sensor margin in a short measurement. Full-stack zero_native_timeout_physics2ms_01 remains raw FAIL because the verifier compared status sample time with timeout Trace time in the same update; the exact 8.768 microsecond difference was identified and FAIL retained. After correction, 824 tests PASS; new runtime zero_native_timeout_physics2ms_02 **PASSED** the complete 120 sim seconds, maximum drain lease-refresh gap 56.211 ms wall, no nonzero commands/motion. Details: terminal_command_window_verification.md.

This qualifies the 2 ms candidate zero-only; moving-stop/navigation has not run on this profile at the checkpoint. The user requested publication of all code with author nvviet05/no co-author; the source snapshot is not a C4 release. C4 remains NO-GO and the overall Stage C goal remains active.
