# A01 — PPO/SAC inference runtime verification

`robot_aplus_rl.policy_runtime.PolicyRuntime.load` explicitly selects PPO or SAC. The caller supplies a SHA-256 from a verified source. The runtime reads the file read-only, checks its digest, and passes those exact bytes to SB3 on CPU. SHA-256 confirms artifact identity. Only use trusted checkpoints because SB3 may deserialize Python data. The model Box must match the shape, dtype and bounds of the 11-dimensional observation and 2-dimensional action. `predict` uses `torch.inference_mode()` and `deterministic=True`, validating both input and returned action.

## Checkpoints used in replay

The Windows source is `C:\Users\Viet.Nguyen.Van\projects\robot-aplus-week9-rl\results`. Reference hashes come from the `historical / seed 0 / all` rows in [final_metrics.csv](../evidence/hyperparameter_search/final_metrics.csv) from merged PR #3. Both ZIPs matched their hashes during Stage A loading. Source files remain unchanged.

| Model | Relative path | SHA-256 |
|---|---|---|
| PPO | `ppo/extended_seed0/final_model.zip` | `0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5` |
| SAC | `sac/extended_seed0/final_model.zip` | `9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54` |

A 360-sample indoor LaserScan from `~/robot_aplus_ws/setup-logs/scan-indoor-default.yaml` was replayed, original timestamp 4,0 s, SHA-256 `6986a3d3702d7cc1b1728346d3928087a97ce4cf5a2639cae203561d599ec521`. Separately recorded odometry at 4,98 s exceeded the 0,15 s skew limit. Replay therefore used the real scan with synthetic pose, goal and clock. Pose was `(0,0,0)` in `odom`, goal `(2,0)`. Data from different times was not combined as a live sample.

| Model | Observed normalized action | Capped target (m/s, rad/s) | First tick after arming at Δt 0,2 s | Stale-data tick 0,4 s |
|---|---|---|---|---|
| PPO | (1,000000, −0,618654) | (0,25, −0,70) | (0,024, −0,12) | `stale_input`, (0, 0) |
| SAC | (0,892406, −0,226438) | (0,25, −0,339657) | (0,024, −0,12) | `stale_input`, (0, 0) |

Both replays exited 0 and repeated predictions on the same observation returned identical actions. Unit tests cover temporary PPO/SAC ZIPs created without training, hash verification before deserialization, mismatched model spaces, invalid observations and non-finite actions.

## Re-run from the repository root

Use Python from the Poetry environment installed from the lockfile, or a compatible interpreter with `PYTHONPATH=ai/src`.

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 poetry run python \
  ai/scripts/verify_offline_policy.py --algorithm ppo \
  --checkpoint /path/to/ppo/extended_seed0/final_model.zip \
  --expected-sha256 0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5 \
  --scan "$HOME/robot_aplus_ws/setup-logs/scan-indoor-default.yaml"
```

The result log is `~/robot_aplus_ws/stage_a_evidence/checkpoint-replay.log`. These results verify offline inference. Navigation performance and live latency have not been measured.
