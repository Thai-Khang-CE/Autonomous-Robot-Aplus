# Nav2 — delivery margin verification (2026-12-09)

## Scope and current decision

The candidate configuration has passed zero-only, moving-stop and Nav2 validation pilots of 5/15/60 seconds. Goal or benchmark completion has not been claimed. The 120 simulation-second validation episode FAIL at the verifier float boundary; see the final addendum. The raw failure is preserved and is not counted as goal success.

The objective is to correct the relationship between producer expiry and consumer freshness without relaxing downstream safety. No model checkpoint, reward, learning hyperparameter or historical data is modified.

## Configuration

- Baseline: `nav2_params.runtime_v4.yaml`, SHA-256 `d7c4148128d1c6b491b32549a7cac5d9739293b4617ea451243bbd4a078cfbd3`.
- Candidate: `nav2_params.delivery_margin_candidate.yaml`, SHA-256 `d04148c6e66a107c56e7fbe0a12ff20ad455b111d4b425102a82ecb69b159071`.
- The only difference is `velocity_smoother.ros__parameters.velocity_timeout`: **0.3 → 0.2 ROS simulation seconds**.
- The adapter retains a source-age limit of **0.3 simulation seconds**. The watchdog retains **0.3 monotonic wall seconds**; stop acceptance retains **0.85 monotonic wall seconds**. Do not subtract timestamps across clock domains.
- The source stamp is still preserved from input; stamp rewriting, stale-zero bypass and automatic re-arm are not enabled.
- The old frozen YAML is not modified. Full-YAML semantic comparison receipt: `candidate_configuration_receipt.json`.

Reducing the upstream timeout reserves at most 0.1 simulation seconds for output delivery/processing before the consumer deadline. This is a design limit, not a guarantee that the scheduler or transport always stays within budget. If delivery exceeds the budget, the adapter still rejects it and the system must fail closed.

## A/B component fixture

The installed smoother and collision monitor were executed using synthetic scans, a dedicated clock and diagnostic topics. The fixture contains no actuator. Delay is injected using the monotonic clock; the fixture updates the simulation clock near wall-rate. Source-age figures are simulation seconds and must not be applied directly to Gazebo with a different RTF.

| Producer timeout | Injected delay | Result |
|---|---|---|
| 0.3 sim s | 0.1 wall s | 6 outputs; 4 accepted, 2 stale rejected; max source age 0.389205 sim s |
| 0.2 sim s | 0.1 wall s | 4 outputs; 4 accepted; max source age 0.291623 sim s |
| 0.2 sim s | 0.2 wall s | 4 outputs; 2 accepted, 2 stale rejected; max source age 0.388669 sim s |

All fixture outputs were zero; every child process exited 0. Fault-injection PASS means rejection matched expectations, not that transport delay was accepted. An initial invocation mistyped an option name and was rejected by argparse before startup; the correct invocation was recorded separately, with no simulation/actuator in that attempt.

The evidence confirms that producer expiry coinciding with the consumer deadline reserves no margin for an old output in transit. It does not prove that a 100 ms delay occurred in the historical run. The old raw run lacks per-stage emission timestamps, so the exact cause of command age 316 ms remains **UNRESOLVED**. The two historical failures, watchdog 304.510 ms and publish 318.592 ms, are also not claimed to be fixed by this change.

## Gazebo verification gate by gate

Every run below uses source fingerprint `aafeceb0c4b95d5acc3ed02f0dbea8a04a8c99ffd626111ce4cb23e2ffd70fd3`, the pinned lifecycle overlay and independent abort. Each next step was run only after reading the previous step's PASS, ownership and stop evidence.

| Run | Result / scope |
|---|---|
| full_zero_candidate | PASS: explicit arm/stop; 400 final commands zero; max watchdog source status age 52.918 ms wall; container exit 0. |
| arc_stop_qualification | PASS: 1.5 wall s synthetic pulse at 0.07 m/s, 0.15 rad/s; Gazebo stop 0.007904 s, odometry 0.173012 s; post-stop travel 0.561/0.910 mm (GT/odom). |
| nav2_validation_pilot5 | PASS smoke: motion observed; GT goal distance 6.161169 → 6.156113 m; stop 0.025166/0.086430 s; 0 command rejection; container exit 0. |
| nav2_validation_pilot15 | PASS smoke: GT goal distance 6.161169 → 6.122805 m; stop 0.031904/0.059936 s; 0 command rejection; container exit 0. |
| nav2_validation_pilot60 | PASS smoke: GT goal distance 6.161169 → 5.986385 m; stop 0.059155/0.066354 s; 0 command rejection; container exit 0. |

Zero and arc use open-validation-00-00. Nav2 pilots use **open-validation-00-06**, the same world but with the initial heading close to the goal direction (approximately 0.3505 rad offset); selected to begin a controlled pilot, not random sampling or a held-out performance estimate.

All pilot outcomes are `pilot_window_elapsed`, not goal completion. Do not aggregate the pilots as multiple benchmark successes. The stop table always uses Gazebo/odometry order; 0.85 s remains unchanged. Do not use a zero-only test as moving-stop evidence.

## Regression and provenance

- Full pytest: **760 passed, 3 warnings**, 41.92 s, exit 0.
- Two ROS package builds: **PASS**, 2 packages finished, 1 min 13 s.
- compileall and diff-check: **PASS**, explicit exit 0 in the receipt files.
- Source/runtime guards from the previous fix still apply; no commit/push/merge/main/Overleaf changes.
- Old failed plans/attempts are still preserved. The candidate does not automatically replace runtime_v4 or reopen plan v9.
- Raw logs, trajectories, commands, clocks, source snapshots and launcher scripts: `ai/evidence/nav2_delivery_margin_20261209/`.

**Insufficient to close Stage C.** Full episode results, Nav2 effectiveness analysis, a new runtime freeze/review and completion of the missing benchmark are required. Successful operation over 5/15/60 s does not retrospectively explain a historical failure that lacks traces.


## Full episode completion and verifier boundary fix

Episode `nav2_validation_episode120` ended **FAIL** in the verifier, not goal success:

- 5,474 Nav2 inputs; **0 command rejection**. The native watchdog had one `episode_timeout`, with no lease-expiration event.
- Ground-truth path length at the last observation 0.865670 m; remaining goal distance 5.355502 m. The 0.25 m goal was not reached.
- Nav2 container exit 0 and clean cleanup.
- The cause of FAIL was reproduced exactly: trace `armed.sim_ns=7948000000`, `episode_timeout.sim_ns=127948000000`; difference **120000000000 ns**. The verifier added floats `7.948 + 120.0 = 127.94800000000001` and rejected status `127.948`.
- The watchdog therefore enforced exactly 120 s; the FAIL result is still preserved. The original artifact is not changed to PASS/a valid timeout.

The `stage_c_episode.py` fix compares integer nanoseconds, converting each component to ns before adding. It does not increase tolerance, reduce timeout or change the C++ watchdog. It also rejects non-finite status timestamps and non-positive timeout/age parameters.

Unit regression includes the exact raw-run boundary: one ns before the deadline must reject, exactly at the deadline and one ns after must accept; NaN/Inf status timestamps must reject. 29 focused timeout/arm tests PASS.

`timeout_boundary_offline_replay.json` is a derivative replay, not a runtime rerun:
- corrected timeout-status validation PASS;
- the same stopping helper measures **0.020883 s Gazebo / 0.020977 s odometry** from the native episode-timeout event, with pre-trigger movement and stopped dwell;
- no final nonzero command receipt after the event;
- raw `result.json` remains FAIL, because the original session's verifier aborted before completing normal evidence finalization.

Runtime after the integer-time fix **NOT RUN in this diagnostic pass**. No additional motion was run after the mandatory failure. The two ROS packages had build PASS before the Python-only boundary fix; C++/launch source is unchanged by this fix. Full regression after the fix is saved in `boundary_fix_pytest.log/.xml` and a separate exit receipt; inspect the terminal result rather than reusing the pre-fix 760-test count.

Requalification for the new source must continue before reopening the held-out benchmark. The timing correction has a specific root cause and replay; the historical command-age failure of 316 ms and old watchdog/publish failures remain unrelabelled.

### Terminal regression result after the boundary fix

**766 passed, 3 warnings, 38.74 s**, pytest exit 0; compileall exit 0 and diff-check exit 0. Results and hashes at `ai/evidence/nav2_delivery_margin_20261209/verification_summary.json`. Git: branch `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`, 20 modified and 310 untracked status entries; no commit/push/merge.
