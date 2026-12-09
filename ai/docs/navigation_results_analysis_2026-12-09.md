# Stage C3 — Limited-results analysis (2026-12-09)

## Status

**PARTIAL — descriptive analysis only; insufficient data for optimization or conclusions comparing algorithms.** No training, tuning, or additional episodes were run in this session.

The analysis is based on plan v9, SHA-256 `84a24f58deba38aad4b1605249fb3b58ddcaaf85920345b5b781aeed8227d483`, and the 900-entry held-out schedule, SHA-256 `87a43099129b6bb1af77d952c39088b3a5d6ea954c159ddf46c110977ea1e155`. The official acceptance specification remains `unverified`; this is a working protocol authorized by the user, not confirmation of official acceptance.

## Policy evidence on the same scenario

PPO and SAC use the same scenario `open-held_out_test-00-00`, the same world SHA-256 `d8e78692f75ab931a0e9dbb41cd3465e1ace2e89f4de9424ff29f7bda703a1b4`, and the same goal and criteria. The results were checked by the validator and adopted by plan v9 from earlier runs.

| Method | Result | Time to goal (sim s) | Path length (m) | SPL | Checkpoint SHA-256 |
|---|---:|---:|---:|---:|---|
| PPO | 1/1 success | 72.573 | 4.768755 | 0.914285 | `0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5` |
| SAC | 1/1 success | 74.670 | 4.979496 | 0.875591 | `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54` |

In this exact single pair of observations, SAC took 2.097 sim s longer and traveled an additional 0.210741 m; its SPL was lower by 0.038694. Each method has only one episode. The Wilson 95% interval for 1/1 success is very wide `[0.2065, 1.0]`. These figures do **not** demonstrate that PPO is better than SAC, are not an estimate of success rate, and must not be used as a benchmark claim.

## Nav2 — safety-aborted attempt

The Nav2 entry on the same scenario ran for approximately 100.9 sim s and did not reach the goal:

- Goal distance increased from 4.252058 m to 4.253376 m; the trajectory recorded 0.002416 m path length and a yaw change of approximately 0.70485 rad. This is not goal-directed navigation success.
- `nav2_commands.csv`: 4,044 accepted, 4 deferred (`source_stamp_in_future`), and 1 rejected (`source_command_stale`).
- The final commands carried the same source stamp of 100.588 s. The last command at simulation time 100.904 s was a zero Twist, age 316 ms, exceeding the freshness limit of 300 ms. The adapter rejected the command; the supervisor entered emergency stop. This is observed fail-closed behavior.
- There was no watchdog lease expiration in the runner result; the watchdog snapshot reported zero wheel targets. However, `exception_stop_observation.json` recorded `stop_latency_verified=false`; this must not be considered a PASS for the 0.85 s stopping criterion.
- The Nav2 container terminated with return code -11 during cleanup; the cause is undetermined. The run remains a failure and must not be changed to success/timeout or silently dropped from history.
- `final_commands.csv` has 4,212 rows; maximum final linear/angular commands were respectively 0.000486 m/s and 0.15 rad/s, within the protocol caps. This does not replace evidence of goal attainment or stop latency.
- The contact event file is empty; this must not be inferred to prove no collision in an incomplete episode.

The trace confirms that the adapter rejected a command with an old timestamp, but does not establish why the source timestamp was not updated in the Nav2 output sequence. No changes were made to the freshness limit, QoS, command semantics, or adapter to bypass the error.

## C2 progress and C3 limitations

Plan v9 has 900 entries (300 scenarios × 3 methods): 2 policy results adopted and one Nav2 attempt run but safety-aborted; the remaining 897 entries are NOT RUN. Three prelaunch failures from old plans are recorded as superseded in provenance and remain preserved. No additional method/scenario was run after the safety abort.

C3 optimization/tuning, statistically meaningful held-out comparison, robustness analysis, and conclusions on the SR 80% target are all **NOT RUN / insufficient data**. There is no basis to optimize checkpoints from two observations on one open layout.

## Raw evidence

- PPO: `ai/evidence/stage_c_c2_benchmark_20261209_04/plan/attempts/001-ppo-open-held_out_test-00-00/` and receipt `adoption_validation_005_ppo/`.
- SAC: `ai/evidence/stage_c_c2_benchmark_20261209_07/plan/attempts/001-sac-open-held_out_test-00-00/` and receipt `adoption_validation_sac/`.
- Nav2: `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/attempts/001-nav2-open-held_out_test-00-00/`.
- Ledger: `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/attempts.jsonl`.
- Plan/schedule: `ai/evidence/stage_c_c2_benchmark_20261209_09/plan/benchmark_plan.json`.

Conclusion: there are two validated successful policy episodes and one Nav2 safety abort. **C3 has completed only the descriptive recording portion; the analysis/optimization work package is not complete.**
