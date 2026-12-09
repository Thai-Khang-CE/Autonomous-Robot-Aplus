# Cooperative shutdown lifecycle qualification

## Current decision

Shutdown/evidence-completion gate **PASS: 10/10 zero-only** on the same source fingerprint. **B1b remains BLOCKED** after the subsequent PPO attempt FAIL before arm due to watchdog expired. SAC was not run after that failure. No benchmark or navigation completion is inferred from the zero-only sequence.

## Changes and cause

The earlier `reliability_live_arm_token/zero_04` attempt had original result PASS but strict audit FAIL: Gazebo received group SIGINT then required SIGTERM/SIGKILL; watchdog writer summary missing. There is no stack yet to identify the stuck thread. The old record is unchanged.

Reuse the existing `FixtureShutdown` in the repo, attached to the model only in the navigation/benchmark fixture. The service callback only sets a flag; the update thread emits Stop. The verifier checks PID/start time/boot/process group, loaded library SHA and a read-only false request before arm. At teardown, request cooperative stop, wait for the exact PID through pidfd, then signal the launch owner. Do not simultaneously signal the entire Gazebo group. Acceptance requires launch exit0, writer joined, contiguous records, dropped0 and no forced SIGTERM/SIGKILL.

World/geometry/checkpoint unchanged; watchdog300ms, E-stop0.85s, heartbeat250ms, speed and acceleration unchanged. Source snapshots before the correction are at `ai/evidence/cooperative_shutdown_validation_20261208/source_before/`.

## Zero-only sequence

| Session | Final zero | Max lease ms | Server exit s | Launch complete s |
|---|---:|---:|---:|---:|
| zero_01 | 117 | 137.408 | 0.465 | 0.672 |
| zero_02 | 133 | 108.912 | 0.628 | 0.836 |
| zero_03 | 142 | 138.602 | 0.685 | 0.996 |
| zero_04 | 129 | 149.276 | 0.589 | 0.848 |
| zero_05 | 128 | 139.150 | 0.713 | 1.034 |
| zero_06 | 116 | 146.254 | 0.653 | 1.065 |
| zero_07 | 167 | 149.072 | 0.550 | 0.762 |
| zero_08 | 126 | 134.971 | 0.526 | 0.734 |
| zero_09 | 107 | 147.693 | 0.698 | 0.959 |
| zero_10 | 114 | 126.810 | 0.549 | 0.759 |

A total of 1279 final commands were all zero; pose/yaw unchanged, wheel targets zero. Each run has its own PID and publisher GID; the auditor compared source hashes and found them equal. Native writer summary complete, dropped0, one update-thread Stop, Gazebo process exit0 before signaling launch. Maximum lease age 149.276 ms <300ms. Teardown time is not stop latency from a moving robot; it is not compared with the E-stop0.85s criterion.

Raw: `ai/evidence/cooperative_shutdown_validation_20261208/zero_01` through `zero_10`; `zero_series_outcomes.json`, `zero_series_verified.json`, each `independent_audit.json`, `cooperative_shutdown_identity.json`, `cooperative_shutdown_completion.json`, launch logs and native writer summaries. `run_zero_only.sh` and `run_zero_series.py` retain exact commands/exit codes. No retry/overwriting old runs.

## PPO after zero-gate

`ppo_01` runtime exit1, watchdog expired at command age311.737ms, **before arm**. The supervisor was not granted permission; no nonzero final commands or displacement. Before expiry, supervisor publish49 completed then did not call publish50 for 314.861ms. Timer45→46 gap323.198ms; publish50 took only 0.417ms. This evidence locates the delay before the next publish, without yet distinguishing executor/lock/GIL/scheduling. Subsequent SAC **NOT RUN**. Historical 304.510ms or 318.592ms are not called resolved.

## Regression

Initial suite: **1 FAIL /429 PASS**: the blocked-worker test did not complete `ready.wait(8)` before arm. Raw failure retained at `regression/`. Timeout/test unchanged. Focused rerun of the unchanged test PASS; full rerun of the unchanged source **430 PASS**, py_compile, two ROS packages build and git diff --check exit0. Commands, durations and exact exit codes at `regression_followup/`, `regression_full_followup/`. The rerun is not used to erase the initial failure.

## Limitations

10/10 PASS demonstrates cleanup and zero-only reliability of the batch, without guaranteeing absolute real-time on the laptop/WSL or replacing the policy-loaded gate. Historical watchdog/publish/rclpy causes remain UNRESOLVED. New diagnosis saved at `ai/evidence/runtime_prearm_stall_20261208/`; motion/benchmark is not expanded while the gate still has faults.


## Git and preservation

Branch `feat/gazebo-policy-adapter`; HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; main remains `063012aa6fc618045ee6b0875ef1aaf56db14306`. Final snapshot: **19 tracked modified,226 untracked entries in git status normal mode,0 staged**. Exact listing: `ai/evidence/runtime_prearm_stall_20261208/git_status_final.txt`; diff stat: `git_diff_stat_final.txt`; tracked patch and source snapshots/SHA manifests retained. The pre-existing untracked core dump is preserved and not added to a commit. No commit, push, merge, main change or Overleaf/checkpoint edits.
