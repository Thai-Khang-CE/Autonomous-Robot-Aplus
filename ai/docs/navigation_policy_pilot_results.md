# Stage C navigation policy pilot — 2026-12-08

**Current status: motion expansion stopped after SAC full validation FAIL `scan_stale`.** Short PASS pilots do not replace stability verification for long episodes and benchmarks. B1b bounded-command/stop qualification remains valid evidence within the measured scope.

The runs below use independently qualified caps of 0,07 m/s and ±0,15 rad/s, the same supervisor/bridge/watchdog, explicit arm, external abort 250 ms, watchdog 300 ms and stop 0,85 s. The real initial goal distance was 3,5511 m. Pilots do not count toward held-out or validation benchmark metrics.

| Run | Recorded sim active (s) | Final goal distance (m) | Stop Gazebo / odom (s) | Navigation |
|---|---:|---:|---|---|
| sac5_01 | 2.214 | 3.5442 | 0.0471 / 0.2184 | Goal not reached |
| ppo5_02 | 2.333 | 3.5427 | 0.0180 / 0.0625 | Goal not reached |
| sac15_02 | 7.248 | 3.3649 | 0.0139 / 0.1549 | Goal not reached |
| ppo15_02 | 7.273 | 3.3582 | 0.0287 / 0.1606 | Goal not reached |
| sac45_03 | 23.843 | 2.2318 | 0.0136 / 0.1538 | Goal not reached |
| ppo45_03 | 19.860 | 2.5102 | 0.0229 / 0.2099 | Goal not reached |

Operator windows are 5/15/45 wall seconds from supervisor arm ACK, without resetting the deadline after Gazebo arm. The runner uses the existing setter stop within the final 2,5 seconds (3-second bound unchanged) and abort heartbeat throughout. The native benchmark timeout remains 120 simulation seconds. Outcome `pilot_window_elapsed` is only pilot completion, not benchmark success/timeout.

## Preserved FAIL results

- `ppo5_01`: before supervisor/arm, startup clock/odom/TF/watchdog exceeded the age of 300 ms. Bounded startup wait fix: only before the final publisher exists, correct boot/epoch/PID, unarmed zero state, no clock rewind/scan invalid; record every gap and restart the entire 2 s freshness interval. No runtime freshness changes or automatic re-arm.
- `ppo5_02`: runtime PASS, old global-age audit FAIL 323,568 ms. The new offline audit verifies all those samples preceded the supervisor; after supervisor max receipt age 24,0 ms. Raw FAIL and old audit preserved; the new file `independent_phase_aware_audit.json` distinguishes phases, without reducing the 300 ms threshold.
- `sac45_02`: clock profile screen FAIL before Gazebo (estimate 1.297 ppm > 1.000 ppm). New Windows QPC measurement of 35 samples: deviation 42 ppm, both uncertainty bounds <1.000 ppm. The mechanism of the transient tick change was not identified; no lasting fix is claimed. Zero-only and the two subsequent 45 s pilots had continuous clock samples, without exceeding the screen. All FAIL results remain preserved.
- `sacfull_03`: FAIL while armed at sim 29,861 s. The last `/scan` at sim 29,8 reached the observer at wall 41264,917284; the next sample at sim 29,85 reached wall 41265,265411 (gap 348,127 ms). The native Gazebo observer also recorded a gap of 318,630 ms. The clock continued advancing without rewind; the native next-scan interval corresponds to 0,05 sim s / 0,31863 wall s. The delay was already present before the ROS `/scan` receive path, but callback timestamps cannot yet separate rendering, native publish or scheduling. No blame assigned specifically to the bridge or inference. The clock guard did not fail in this run (88–101 ppm).

The independent abort was received by the watchdog at wall 41265,339339, wheel targets latched zero. Odom snapshot near zero. This failure snapshot is insufficient to verify formal stop dwell; no stop gate PASS is recorded for the FAIL run. PPO full, current Nav2 and 900 held-out episodes **NOT RUN**. No automatic retry or continuation with another policy after the armed failure.

## Regression and provenance

Revision after the startup fix: 561 pytest, failures=0, errors=0, skipped=0; both ROS package builds PASS, py_compile/diff-check PASS.
Commands/exit codes and raw logs in `ai/evidence/navigation_policy_pilots_20261208/regression/`. Raw CSV/JSONL, trace completion, clock monitor and FAILs in the same evidence root. Snapshot of 503 source/config files and tracked patch in `ai/evidence/stage_c_runtime_freeze_20261208/`; original checkpoints unchanged.

Timing metadata corrected to match actual code: policy worker 0,2 s (5 Hz) from `environment.yaml`, separate supervisor 0,05 s (20 Hz). No runtime frequency change. Cap clipping 0,07/0,15 versus numerical 0,35/1,5 is not uniform time scaling; its effect on curvature must be analyzed in the results.

The next step is no-motion only: measure WorldStatistics, sensor cadence and resources in a long session, identify a simulator configuration that meets freshness under load. Do not open the benchmark before any new profile is qualified.
