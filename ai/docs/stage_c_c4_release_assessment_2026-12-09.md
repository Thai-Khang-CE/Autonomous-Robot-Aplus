# Stage C4 — Simulation Release Assessment (2026-12-09)

## Release decision

**NO-GO — insufficient evidence to declare Stage C complete or publish a simulation release.**

The release assessment document has been completed based on the current state and verifiable evidence. The NO-GO decision is not an official acceptance result: the capstone acceptance specification remains `unverified`. Plan v9 uses `user_authorized_working_protocol`; this is a working protocol and does not replace institutional/project-owner approval.

## Criteria matrix

| Item | Status | Basis |
|---|---|---|
| B1b safety / policy motion | **LIMITED EVIDENCE; REVIEW PENDING** | Historical bounded motion and fault-containment results exist. The latest Nav2 episode was blocked by the supervisor because the command timestamp was stale; stop latency for this abort was not verified within the 0.85 s limit. Limited results are not elevated to full acceptance. |
| C0 protocol / manifest | **PARTIAL PASS** | Protocol, manifest, metric code and immutable plan exist; the official acceptance specification is unverified. The freeze receipt records previous model physical equivalence as UNVERIFIED. |
| C1 closed-loop qualification | **PARTIAL / NOT ACCEPTED** | PPO and SAC each have one revalidated goal-reaching episode on one open scenario. Nav2 has not reached the goal; full localization/feedback and fault-handling qualification have not been demonstrated across multiple scenarios. |
| C2 held-out benchmark | **FAIL / INCOMPLETE** | 2/900 policy entries accepted; the Nav2 entry was safety-aborted after a 316 ms old zero command. The remaining 897 entries are NOT RUN; insufficient data for SR/CR/TR/SPL comparison. |
| C3 analysis / optimization | **PARTIAL** | Descriptive analysis exists for n=1/PPO and n=1/SAC on the same scenario. No inferential comparison, validation sweep, robustness analysis, tuning or retraining. |
| C4 release readiness | **NO-GO** | Benchmark coverage is unmet, all safety/reproducibility criteria are not yet verified, and there is no formal acceptance spec. |

## Reasons for retaining NO-GO

1. The Nav2 run produced an active safety event. The adapter rejected a zero `TwistStamped` command with source stamp 100.588 s at sim time 100.904 s; supervisor emergency-stop was triggered. The safety system failed closed, but the upstream cause of the retained old stamp and recovery capability have not been verified.
2. `exception_stop_observation.json` records unverified stop latency. Watchdog zero targets after stop are insufficient to prove the 0.85 s criterion.
3. PPO/SAC each have exactly one success on one open scenario. Results do not represent indoor/narrow categories or the policy population.
4. 897/900 schedule entries have not run. The 80% target or Nav2/PPO/SAC comparison cannot be evaluated.
5. Nav2 container cleanup has return code -11, with no root cause yet.
6. The official acceptance specification has not been found/verified. The working protocol cannot serve as its own evidence of formal approval.

## Preserved evidence

- Benchmark plan v9: SHA-256 `84a24f58deba38aad4b1605249fb3b58ddcaaf85920345b5b781aeed8227d483`.
- Frozen schedule SHA-256 `87a43099129b6bb1af77d952c39088b3a5d6ea954c159ddf46c110977ea1e155`.
- PPO/SAC adoption receipts and raw traces are in the plan 04 and plan 07 directories.
- Nav2 failure and cleanup evidence are at `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/attempts/001-nav2-open-held_out_test-00-00/`.
- Current regression artifacts: `ai/evidence/stage_c_c2_benchmark_20261209_09/regression/`.

## Conditions for reconsideration

This is a list of remaining work, not authorization to run additional motion independently:

1. Analyze offline why the Nav2 source timestamp remained at 100.588 s and why a stale zero command was sent to the adapter; do not relax freshness/watchdog limits or accept old commands.
2. Separately diagnose Nav2 container return code -11 from logs/core evidence if retained; do not assign a cause without a trace.
3. Build unit/integration fixtures confirming freshness, zero-stop and failure semantics; run regression after every fix.
4. Present results for review and create a new plan/source freeze with clear provenance. Observed entries must not be overwritten or rerun as though they had never been seen.
5. Reopen Gazebo motion only when the relevant safety gate has been reviewed/passed; then continue unrun scenarios under the approved protocol.
6. Complete the benchmark, C3 analysis with sufficient data and formal acceptance checks before considering release.

No new motion, training, tuning, push, merge, main changes or Overleaf changes in this assessment.

## Environment checks

- Full pytest on the current working tree: **751 PASS**, exit code 0; 751 progress dots, no failure/error marker. Log: `regression/pytest_full_retry_02.log`.
- Colcon: **2 packages PASS** (`robot_aplus_description`, `robot_aplus_simulation`); log: `regression/colcon_build_current.log`.
- Python compileall: **PASS**, log `regression/compileall.log`.
- `git diff --check`: **PASS**, log `regression/git_diff_check.log`.
- Runtime environment: Ubuntu 24.04 / WSL2, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3. Gazebo was not rerun after the safety abort.

Final conclusion: **the C4 report has been prepared; Stage C-SIM and release acceptance ARE NOT COMPLETE.**


## Git state at report completion

- Branch: `feat/gazebo-policy-adapter`
- HEAD: `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`
- Working tree: **dirty** — 20 tracked files modified, 304 untracked status entries; no tracked deletion/rename.
- No commit, push, merge or main edits.
- Full snapshot: `ai/evidence/stage_c_c2_benchmark_20261209_09/regression/git_status_after_c4_reports.txt`.


## Addendum — subsequent offline diagnosis, 2026-12-09

The installed velocity smoother was checked with zero only on a diagnostic topic: 6 outputs retained the source stamp, maximum age 278.8 ms, process exit 0. The input-stamp retention configuration explains the repeated-stamp mechanism; there are insufficient timestamps to decompose the 316 ms age of the full Nav2 attempt.

The benchmark environment had omitted a previously qualified lifecycle overlay. An A/B fixture without actuators reproduced stock lifecycle container -11, while the patched overlay exited cleanly. This is environment and minimal-fixture evidence; it does not verify the library mapping of the terminated full Nav2 PID or assert that all full-stack -11 failures are fixed.

Details and raw evidence: [Nav2 diagnosis](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md). No new Gazebo motion. C4 remains NO-GO; the overall Stage C goal remains active.


## Addendum — full-stack zero-only after dependency guard, 2026-12-09

A lifecycle dependency guard was added to the benchmark runner: the stock library is rejected; actual overlay loader mapping/hash must match the qualification receipt. The Gazebo zero-only session with the correct overlay **PASS**: 429 final commands zero, 0 watchdog expiry, ground-truth drift 0, explicit arm/stop accepted, Nav2 container exit 0 and no process remained alive after cleanup. No goal/policy/motion; no moving-stop measurement.

Current regression: **760 pytest PASS**, 2 ROS packages build PASS, compileall/diff-check PASS. The initial failure due to a missing workspace overlay is retained with raw logs. Plan v9 was not resumed because current source/config changed. The Nav2 source-command age 316 ms failure during navigation has not been fully localized; C2 motion remains BLOCKED and C4 remains NO-GO. See [updated diagnosis](nav2_stale_stamp_and_overlay_diagnosis_2026-12-09.md), raw evidence `ai/evidence/nav2_stale_stamp_diagnosis_20261209/`.


## Addendum — delivery margin and integer-time fix, 2026-12-09

A Nav2 candidate reducing only upstream velocity_timeout from 0.3 to 0.2 simulation seconds was qualified. The consumer source-age limit 0.3 sim s, watchdog 0.3 wall s and stop limit 0.85 wall s remain unchanged. A/B zero-only with injected delay confirms better margin but does not prove the root cause of historical command-age 316 ms.

The candidate passed zero-only, arc moving-stop and Nav2 validation pilots of 5/15/60 wall seconds; the pilots had actual motion, 0 command rejection, container exit 0, stop within 0.85 s. Goal not reached. Not counted in held-out metrics.

The subsequent full validation episode returned FAIL in the verifier although the native watchdog ran exactly 120000000000 ns. A new root cause was identified: float 7.948 + 120.0 is very slightly greater than 127.948. Fixed using integer-nanosecond comparison; tests check deadline -1/0/+1 ns. Offline replay confirms timeout and measures stop 0.020883/0.020977 s (Gazebo/odom); the raw run retains FAIL.

Post-fix regression: **766 pytest PASS**, compileall/diff-check PASS, exit 0. Two ROS packages build PASS before the Python-only boundary fix, C++/launch source unchanged. Runtime after the boundary fix NOT RUN in this round; review/requalification gate retained before held-out. **C4 remains NO-GO and the Stage C goal remains active.**

[Full report and raw paths](nav2_delivery_margin_verification_2026-12-09.md). No commit/push/merge/main/Overleaf changes.
