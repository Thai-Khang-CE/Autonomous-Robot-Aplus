> **Update status 2026-12-08:** B1b bounded safety has PASS evidence; PPO/SAC pilot runs of 5/15/45 seconds at 0,07 m/s, +/-0,15 rad/s all moved toward the goal and stopped safely, but did not reach the goal. A longer SAC episode FAILed with `scan_stale` while armed; motion expansion was stopped. The observer timestamp race was reproduced and fixed separately; zero-only 120 s after the fix PASS. A no-motion test of the 2 ms physics configuration is underway to improve sensor headroom. Stage C is not complete, and the held-out benchmark has not run. The statuses dated 2026-12-07 below are historical. See [current pilot](navigation_policy_pilot_results.md), [observer race](observer_freshness_race_analysis.md), and [snapshot v4](navigation_runtime_freeze.md).

# Stage C checklist - Gazebo navigation benchmark

## Current decision - 2026-12-07

The user asked to finalize the parameters and continue Stage C-SIM in Gazebo after each safety gate. The working protocol currently references manifest v3: 300 held-out scenarios (100 per category, 10 unique worlds/category), 90 validation scenarios (30 per category), goal tolerance 0.25 m, hold 1.0 s, and timeout 120 s of simulation time. The official acceptance specification remains unverified; Stage C is not complete.

The current scope is **Stage C-SIM** after B1b. The user authorized completing Stage C in Gazebo after each safety gate and finalized the numbers in the working protocol. The official acceptance specification, task ID, and approver outside the repository remain unverified; this checklist does not turn the working values into official requirements. Do not control a real robot.

## Offline preparation

- [ ] **Finalize the specification and approver.** Record the source, version, owner, acceptance criteria, duration, and approved motion scope. Compare the [B1b record](policy_integration_completion_review.md) with the Stage C entry conditions. If completing navigation is required to enter Stage C, approve that pilot separately.
- [ ] **Freeze the configuration and checkpoints.** Record the Git SHA or diff SHA, ROS/Gazebo/RMW, UDP loopback profile, world, model, footprint, LiDAR configuration, 11D observation, action scaling, limits, and PPO/SAC checkpoint SHA-256. Clearly record how to reproduce the setup in the exact environment.
- [ ] **Define one episode.** Finalize the start position/orientation, goal, goal radius, time spent within the goal region, timeout, collision criterion using contact or ground truth, and priority when multiple conditions occur together. Specify simulation time for the episode and monotonic wall time for safety/runtime. Finalize reset, clock/TF synchronization, fresh sensors, explicit arming, and disarm conditions.
- [x] **Freeze the offline scenario set v3.** Use a manifest with IDs and world/map version, start/goal pose, seed, and reference path if available. Split into open, indoor, and narrow. Separate train, validation, and test; keep the test set held out from tuning. Check that passages fit the footprint and goals are feasible. Current manifest v3: 90 validation (30/category) and 300 held-out test (100/category), 10 unique worlds/category; test IDs were frozen before tuning and are identical for Nav2/PPO/SAC. Route/hash/SDF/package-share path validation PASS; the official acceptance spec remains unverified.
- [ ] **Prepare the Nav2 baseline.** Verify planner/controller version, map, localization, footprint, and command path; keep only one navigation method active at a time. Nav2, PPO, and SAC must use the same supervisor and finalized limits. Record the information difference between Nav2 with map/localization and DRL using LiDAR plus a relative goal.
- [x] **Define metrics and test them offline.** SR, CR, and TR over valid episodes; time to goal for successful episodes; path length from the selected pose source; SPL only when a shortest feasible path based on the footprint is available. Report results by category, the valid denominator and all attempted runs, infrastructure failures, safety interventions, clearance, and timing separately. For rate comparisons, report confidence intervals and sample counts. The SR >=80% target is a roadmap target to verify.
- [ ] **Prepare evidence storage.** Store the manifest, hash, seed, candidate/applied-command logs, pose/odom, sensor age, stop trigger, outcome, and reason for every episode. Separate training seeds, scenario seeds, and evaluation repeats. Test success, collision, timeout, infrastructure-error, and incomplete-trace cases with synthetic data.
- [ ] **Define the pilot stop gate and abort mechanism.** Verify publisher ownership, watchdog, clock source, sensor/TF, and direct abort to Gazebo. Measure when abort is requested and actually latched, including client startup delay. Finalize how to stop the whole batch after a safety fault or evidence loss.

- [ ] **Reconfirm the pilot configuration after B1b.** The B1b fixture uses LiDAR at 20 Hz in simulation time and a separate Fast DDS UDP loopback command bridge. Finalize LiDAR frequency, load/RTF, fingerprint, and stop thresholds for the Stage C configuration. Check episode reset/re-arm and measure abort latency to the latch event under expected pilot load.

## Execute only after corresponding motion approval

- [ ] **Navigation and stop pilot.** Run Nav2, PPO, and SAC separately on a small set of finalized controlled scenarios. Verify actual movement, goal completion by the criterion, and stopping. Compare applied commands, ground truth, odometry, contact, and traces. Stop at the first mandatory failure. A pilot used to tune configuration does not count toward held-out results.
- [ ] **Run a small evaluation-pipeline trial.** Check independent reset, correct per-episode data, valid denominator, simulator stability, and complete logs for all three methods.
- [ ] **Run the frozen held-out benchmark.** Use the same scenarios, limits, end conditions, and number of repeats that were decided. Preserve every attempt and failure; distinguish infrastructure errors from collisions or policy timeouts.
- [ ] **Analyze and optimize in controlled rounds.** Compare by category and record baseline limitations and input information. Tune only on validation, save new checkpoints separately, and keep the original checkpoint. A changed configuration needs an evaluation appropriate to the contract.
- [ ] **Finalize the report and reproducibility.** Export per-episode tables, summary metrics, failure lists, run scripts/commands, and manifest. Assess the roadmap target from actual measurements, record known limitations and release-assessment conditions. Stage C-REAL and hardware are separate scopes.

[Stage C source and status inventory](navigation_scope_inventory.md)

Current status: historical B1b fixture PASS results are retained, but Stage C motion on the currently used Gazebo configuration is **BLOCKED** by stale scans/simulator stalls. C0 offline preparation is **PARTIAL PASS**; C1 pilot and benchmark are **NOT RUN**. See [Stage C execution status](navigation_execution_status.md) and [B1b record with the new addendum](policy_integration_completion_review.md).



## Offline preparation tools

- [x] The working protocol and metric definitions are saved; official capstone acceptance values/approver remain unverified.
- [x] The pure-Python episode aggregator handles outcome counts, Wilson intervals, path/SPL, and safety events.
- [x] Paired cluster bootstrap compares success on the same scenario IDs, stratifies by category, and resamples by world SHA; tests cover mismatch/infrastructure/low-cluster cases.
- [x] Manifest v3 is frozen: 300 held-out + 90 validation; 30 unique test maps, 10/category. Hashes, route feasibility, and 39 SDF PASS.
- [x] Regression on 2026-12-07: 326 pytest PASS, two ROS package builds PASS, compileall PASS, git diff --check PASS. Logs at ai/evidence/stage_c_finalization_20261207_01/.
- [ ] Checkpoint hashes/config fingerprint and the end-to-end episode evidence pipeline are still missing.
- [ ] The Gazebo simulator/sensor freshness gate must be fixed and verified before any Stage C motion.
## Addendum runtime gate — 2026-12-07

- [x] Strict zero-only pre-arm on the default WSL renderer, manifest v3, build unique_v3.
- [x] Zero-only independent abort guard: Gazebo watchdog recorded emergency_stop and the final command remained zero.
- [ ] Bounded moving-stop: **FAIL** - there was insufficient odometry motion before stop to measure stopping; this does not count as stop PASS.
- [ ] B1b/C1 Stage C motion, policy navigation, and held-out benchmark: still BLOCKED/NOT RUN.
- [ ] PPO/SAC checkpoints for Stage C have not been verified in the workspace.

See [runtime gate update](navigation_runtime_gate_update.md) and preserve the raw PASS/FAIL runs.

## Current gate update — bounded stop evidence, 2026-12-07

- [x] Failure artifact writer isolated: exception odometry, final commands, and watchdog status are preserved independently and existing files are not truncated; three focused tests PASS.
- [x] Current regression after this correction: 329 pytest PASS, both ROS packages build, compileall and git diff --check PASS.
- [ ] Motion-stop acceptance remains open: latest bounded pulse had three nonzero wheel-target samples but did not meet the pre-stop odometry velocity gate. Do not start PPO/SAC/Nav2 or held-out episodes.
- [ ] Stage C remains incomplete: checkpoint identity and goal-navigation evidence are not verified; C2/C3/C4 remain NOT RUN.
- [ ] Historical watchdog timing root cause remains unresolved.

## Reverification update - 2026-12-07

PPO/SAC seed 0 checkpoints were found and verified again, including CPU replay. Zero-only pre-arm and independent abort PASS. The next moving-stop attempt had odometry at 0,01422 m/s before the trigger and verified offline that stopping began within 0,081 s, but **FAILed** because the supervisor published another nonzero command about 7,947 ms after the trigger, before processing the stop callback. This newer result supersedes the current-blocker description above. Gate B1b/C1 remains **BLOCKED**, and C2-C4 remain **NOT RUN**. [Results and trace](navigation_stop_trigger_ordering.md).

## Stop verification and pilot update

Three deadline-based stop tests PASSed on the same validation world, including straight motion and two combined-turn directions. The zero-only gate for the near-goal Nav2 pilot configuration FAILed because LiDAR/TF were stale and the abort heartbeat was interrupted. No goal or motion command was sent in the two pilot checks. The pilot, PPO/SAC closed-loop Stage C, and benchmark remain NOT RUN. [New results and limitations](scheduled_stop_verification.md).

## Nav2 runtime update

AMCL/Nav2 and Gazebo topic metadata checks have moved to direct APIs. The 2-thread llvmpipe configuration verified unique command ownership and zero-command arming, then FAILed because of a 500 ms native LiDAR gap. The pilot gate remains BLOCKED; no goal was sent. [Inspection report and distinguished causes](nav2_runtime_stability.md).

## Nav2 goal-reaching pilot update

Nav2 completed one Gazebo pilot toward a 0,60 m goal and reached 0,2436 m ground-truth distance with a dwell of 1,012 s. Test configuration: Nav2 composed, a 2 ms world copy, LiDAR at 30 Hz, native abort, and limits of 0,02 m/s / +/-0,04 rad/s. Container cleanup still produces SIGSEGV, even when only the launch owner is signaled. Formal benchmark, PPO/SAC piloting, and held-out benchmark have not run. [Run details and limits](nav2_composed_pilot.md).

## Teardown and PPO/SAC pilot update - 2026-12-07

Nav2 teardown on the pilot configuration PASSed zero-only twice after applying the Jazzy lifecycle-manager patch and keeping the behavior library alive for the container lifetime. The official-source run confirmed container exit code 0 and that all 427 final commands were zero. In the old record, PPO and SAC moved and then stopped when the 120 s simulation-time limit elapsed; neither reached the goal. PPO stopped in the goal region according to odometry even though ground truth was still 0,521 m away. The supervisor rejected SAC scans of `+Inf` because its no-return configuration differed from the worker; it was synchronized and replay-verified. This run was zero-only. The benchmark gate remains BLOCKED while the exact pilot result is checked against ground truth and multi-session heartbeat stability. [Report and raw evidence](nav2_cleanup_and_policy_feedback.md).
<!-- STAGE_C_C4_ASSESSMENT_2026_12_09 -->


## Addendum - current status 2026-12-09

- [x] **C0 offline preparation:** protocol, manifest, and metric tooling exist; the official acceptance specification remains unverified.
- [~] **C1 navigation qualification:** one PPO and one SAC success episode on the same open scenario; insufficient to confirm full qualification.
- [ ] **C2 held-out benchmark:** 2/900 policy entries were accepted; the Nav2 attempt was safety-aborted; 897 entries have not run. Stopped after failure; no retry.
- [~] **C3 analysis & optimization:** descriptive analysis for n=1/method is complete; optimization, robustness, and inferential comparison have not run.
- [x] **C4 release assessment:** assessment prepared with a **NO-GO** decision. This is an assessment deliverable, not Stage C release acceptance.

Latest evidence: [C3 partial analysis](navigation_results_analysis_2026-12-09.md), [C4 release assessment](simulation_release_assessment_2026-12-09.md), [Nav2 raw run](../evidence/stage_c_c2_benchmark_20261209_09/plan/attempts/001-nav2-open-held_out_test-00-00/).
