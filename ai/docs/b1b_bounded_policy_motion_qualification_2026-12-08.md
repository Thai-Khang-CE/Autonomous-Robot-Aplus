# B1b — Bounded policy-motion requalification (2026-12-08)

## Decision

**PASS — bounded SAC command, motion, and stop qualification on the recorded isolated Gazebo configuration.** The prior no-motion cause for the 0.5 s SAC attempt was reproduced in its records: the one-shot `gz service` arm transaction took 642.668 ms, outlasting the 0.5 s command window. A persistent native Gazebo service client now warms the read-only path before arming and performs one explicit `true` request. In the current SAC run that request completed in 5.063 ms, then current-epoch policy output reached the supervisor and produced measured motion.

This does **not** establish goal navigation success or close every historical B1b issue. The measured goal distance slightly increased, no goal was reached, and extended navigation, PPO, policy-active fault injection, and benchmark trials were not run. The historical 304.510 ms watchdog expiration, 318.592 ms publish delay, and `rclpy._take_subscription` RuntimeError remain **UNRESOLVED**. Stage C motion remains **NOT AUTHORIZED** under the supplied Stage C context.

## Preserved preflight issue and checkpoint identity

An initial SAC invocation was correctly rejected before ROS/Gazebo startup because the `--expected-sha256` value copied from the historical manifest was only 62 hexadecimal characters. The checkpoint itself is 3,116,698 bytes. `sha256sum` and Python `hashlib` independently read the same file and returned the 64-character digest `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`. The historical manifest was not edited. The corrected invocation used that directly measured digest and the existing SAC seed-0 checkpoint; no training or checkpoint modification occurred.

The rejected invocation created no run directory, worker, supervisor, Gazebo process, arm, or command. Its traceback and classification are preserved at `../evidence/estop_probe_diagnosis_20261208_01/native_arm_sac_bounded_05s_01_preflight_failure.log` and `native_arm_sac_bounded_05s_01_preflight_classification.txt`. The old 2026-12-06 no-motion run remains **FAIL** and has not been relabelled.

## Motion-envelope confirmation with the new arm client

Both runs used the isolated `open-validation-00-00` fixture, a 0.5 s pulse, the independent Gazebo abort monitor, a 0.02 m/s linear cap, a 0.04 rad/s angular cap, and the unchanged 300 ms watchdog and 0.85 s stop limit. Each run had one explicit supervisor arm, one downstream arm, and an exclusive supervisor `/cmd_vel` owner.

| Run | Gazebo motion observed | Stop to Gazebo pose | Stop to odometry | Final commands after stop | Result |
|---|---:|---:|---:|---:|---|
| Positive arc, `v≤0.02`, `ω=+0.04` | 2.485 mm drift; +0.007517 rad yaw | 15.461 ms | 33.364 ms | 0 nonzero | PASS |
| Negative arc, `v≤0.02`, `ω=−0.04` | 4.444 mm drift; −0.011698 rad yaw | 20.189 ms | 21.631 ms | 0 nonzero | PASS |

Both runs retained the same isolated world/manifest hashes. No watchdog-expiration event was recorded; the scheduled stop and independent abort latched the explicit emergency-stop state. Raw logs are in `../evidence/estop_probe_diagnosis_20261208_01/native_arm_arc_positive_02/` and `native_arm_arc_negative_01/`. Earlier wrapper/setup failures before simulation are preserved as separate files and are not motion runs.

## SAC bounded policy run

- Scenario: `open-validation-00-00`; initial pose `(-0.85, -0.15, 0.463186 rad)`; goal `(-2.75, 2.85)`.
- Initial goal distance: 3.551056 m; final: 3.551129 m. Goal was **not reached** and this 0.5 s smoke is not a goal-navigation evaluation.
- Checkpoint: existing SAC `extended_seed0/final_model.zip`; SHA-256 `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54`.
- The explicit Gazebo arm request completed once, with no retry, in 5.063 ms. The separate `false` readiness warm-up completed in 204.278 ms outside the motion window.
- Deadline: `CLOCK_MONOTONIC` 8,261.035821128 s to 8,261.535821128 s (exactly 0.500 s), same WSL boot ID throughout. The 300 ms watchdog and 0.85 s stop acceptance criterion were unchanged.
- Worker produced 83 candidates overall. Startup clock-source/topology checks failed closed while the world clock was not yet ready, then the worker recorded current-epoch input/TF and `applied` decisions. In the command window, two nonzero policy candidates were observed (up to 0.02 m/s and 0.04 rad/s). The supervisor forwarded them under the leased watchdog state and acceleration limit; three nonzero `/cmd_vel` publications were recorded, peaking at 0.01801 m/s and 0.04 rad/s. The source timestamp in the forwarded supervisor decision matched the fresh worker candidate timestamp; the supervisor was the sole `/cmd_vel` publisher.
- Gazebo pose changed by 0.733 mm and +0.003315 rad yaw; odometry independently changed by 0.733 mm and +0.003087 rad. This is observed policy-driven motion, though very small.
- At the unchanged monotonic deadline the supervisor and downstream stop path latched. Stop-to-confirmed-zero was 8.823 ms by Gazebo pose and 145.215 ms by odometry, both below 0.85 s. Post-trigger residuals were 0.126 mm Gazebo / 0.230 mm odometry and 0.000430 / 0.000760 rad respectively. Final odometry velocity was zero.
- No nonzero final commands occurred after the terminal stop. The independent abort process received the correlated `policy_command_deadline` trigger and returned success. The latest observed watchdog-status source age was 43.894 ms, below 300 ms. No goal completion or benchmark metric is claimed.

Raw trajectory, policy candidates, final commands, clock, TF, scan, supervisor, watchdog, independent-abort, arm-client, and lifecycle traces are in `../evidence/estop_probe_diagnosis_20261208_01/native_arm_sac_bounded_05s_02/`. Timestamp association uses recorded source/monotonic times and current epoch; no diagnostic identifier was injected into production `Twist` messages.

## Regression and repository state

Current-code verification: **372 pytest passed, 1 warning**; both ROS packages built; `py_compile` and `git diff --check` passed (exit 0). Exact output and commands are in `../evidence/estop_probe_diagnosis_20261208_01/native_arm_final_regression_01/`.

The work remains local on `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`. No commit, push, merge, `main` change, Overleaf edit, or checkpoint edit was made. The repository already contained substantial dirty work; the full status snapshot and diff summary are preserved in the regression evidence folder.

## Status

| Item | Status |
|---|---|
| Persistent Gazebo arm-client correction for the measured 0.5 s no-motion cause | PASS for this tested setup |
| Positive and negative bounded combined-motion stops | PASS |
| SAC policy candidate → supervisor → `/cmd_vel` → measured Gazebo/odometry motion | PASS for the 0.5 s smoke |
| SAC stop within original 0.85 s criterion | PASS |
| Goal-directed progress / goal completion | NOT RUN / not demonstrated |
| PPO bounded motion on this exact latest fingerprint | NOT RUN in this cycle |
| Policy-active sensor-loss and inference-failure injection on this exact latest fingerprint | NOT RUN in this cycle |
| Historical watchdog, publish-delay, and rclpy root causes | UNRESOLVED |
| Stage C motion and benchmark | NOT AUTHORIZED / NOT RUN |

**Gate recommendation:** The specific “SAC produced no motion because downstream CLI arming consumed the bounded window” blocker is resolved and the bounded SAC motion/stop gate passed on this configuration. This evidence supports a separate review of the next B1b acceptance step; it does not authorize longer navigation or Stage C motion, and it does not erase unresolved historical failures.


## Addendum — PPO 0,8 s harness assertion review (2026-12-08)

The latest PPO 0,8 s run remains **FAIL** according to result.json. The trace shows that the harness rejected an old Gazebo wheel-target sample at +3,415 ms source time (+4,056 ms observer receipt), before the supervisor processed the stop request at +4,878 ms. After zero publish, watchdog receive and lease refresh, the Gazebo target latched zero at +23,423 ms. Replaying the unchanged verify_stopping() yields PASS: Gazebo 23,423 ms, odometry 19,319 ms, no nonzero final command after the deadline and no wheel-target reactivation. The 0,85 s threshold and 0,20 s dwell are unchanged. This is an immediate-assertion-condition error in the harness for this run; it does not explain the historical watchdog/publish failures. The harness has been fixed offline but has not been rerun in Gazebo. See [full diagnosis](b1b_ppo_bounded_stop_harness_correction_2026-12-08.md) and [raw re-analysis](../evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_01/offline_stop_reanalysis.json).
