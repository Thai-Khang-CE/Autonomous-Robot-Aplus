<!-- English translation; original record unchanged. Source: ai/evidence/wsl_clock_rate_recovery_20261208/remediation_report_before_fallback.md; SHA256: 06e8c10030f5e33f53edd6473795b33758b7e5f229187d9cac3c0934ea30e480 -->

# WSL Time-Synchronization Conflict Remediation and B1b Requalification

**Update 2026-12-08.** The WSL clock configuration issue was directly measured and corrected. Current qualification: **10/10 zero-only PASS**, bounded arc/PPO/SAC movement and stopping PASS, LiDAR-loss/inference-hang/correlated E-stop PASS. This is limited integration-path acceptance on two explicitly documented profiles; it does not demonstrate goal navigation completion or the Stage C benchmark.

## Confirmed findings

The machine runs WSL 3.0.5.0, kernel 6.18.58.1-microsoft-standard-WSL2, Ubuntu 24.04, ROS Jazzy, and Gazebo Harmonic 8.15.0. Hyper-V implicit time synchronization was enabled (`timesync_implicit=Y`) while Ubuntu's `systemd-timesyncd.service` was also active/enabled. Dmesg contains “Time jumped backwards” records. The clocksource is `tsc`.

Independent measurement used Windows high-resolution QPC and a resident C probe in WSL. Each Linux snapshot was taken between QPC request/response measurements and recorded `CLOCK_MONOTONIC`, `CLOCK_MONOTONIC_RAW`, `CLOCK_REALTIME`, boot ID, and read-only `adjtimex(modes=0)`. **Elapsed intervals** were compared; timestamps with different clock origins were not subtracted. Host interval bounds from round trips are retained in the analysis JSON.

| Measured window | Windows QPC | WSL MONOTONIC | Rate error |
|---|---:|---:|---:|
| Before correction, 65 samples | 64.792384 s | 62.778864 s | −31,076.49 ppm, about −3.108% |
| After settling, final 90 samples | 90.075712 s | 90.077229 s | +16.85 ppm |
| Trong qualification/motion, 365 samples | 368.383076 s | 368.403986 s | +56.76 ppm |
| Trong fault fixtures, 365 samples | 368.325622 s | 368.347705 s | +59.95 ppm |
| Final fault/regression window, 857 samples | 866.734711 s | 866.823594 s | +102.55 ppm, about +0.0103% |

The baseline had tick=9167 and 10000 microseconds; a 10 s interval ran about 8.33% slow. In the baseline, MONOTONIC_RAW matched the host within about −32.44 ppm, a large difference from MONOTONIC. Sharing a boot and the CLOCK_MONOTONIC name only shows that timestamps can be placed on one timeline; **it does not prove that the timeline rate matches physical seconds**. Older measurements without host calibration must be interpreted with this limitation.

In the final window, tick values were 10001 and 10008; measured 10 s segments ranged from −71.11 to +404.59 ppm, and the full interval was +102.55 ppm, with maximum host RTT of 5.837 ms. These small adjustments are not equivalent to the baseline tick 9167. The clocksource was not changed to make measurements appear better.

## Controlled correction

Only the environment configuration was changed:

```bash
sudo systemctl disable --now systemd-timesyncd.service
```

The service is now inactive/disabled; Hyper-V implicit synchronization remains enabled. The clocksource was not changed, and no manual time/tick/frequency was set; WSL was not rebooted; Docker or existing observers were not stopped; Python/ROS/Gazebo were not reinstalled. `environment_change.json` records the command, exit 0, boot ID, timestamps, and confirmation that no controller was active during the change. Pre-correction configuration/service/dmesg/process snapshots are retained.

Ubuntu explains that guest NTP can conflict with Hyper-V and recommends disabling `systemd-timesyncd` on Ubuntu 24.04 when implicit sync is used: [Ubuntu WSL time synchronization](https://ubuntu.com/wsl/docs/stable/explanation/time-sync/). The symptom on WSL 3.0.5.0/kernel is also present in [WSL issue 42426](https://github.com/microsoft/WSL/issues/42426); the issue is supporting evidence only, while the measurements on this machine are the basis for the conclusion. An upstream PR is not treated as an installed upgrade.

This confirms an **environment clock-configuration and rate error**. There is insufficient retrospective evidence to claim that it caused the watchdog 304.510ms event, publish 318.592ms event, or rclpy RuntimeError. Those three historical root causes remain **UNRESOLVED**. They did not recur in the runs below after the correction; new PASS results are not used to relabel old FAIL results.

After stopping the service, there was still an approximately 30s settling interval with tick 9167, and UTC resynchronized after about 74s. All of `after_settling` was retained, and verification began only after a stable 90-sample window; the bad interval was not removed from the raw trace. The configuration change persists via disable; behavior after a Windows/WSL reboot has NOT RUN.

The reversal command is saved for intentional restoration of the prior configuration:

```bash
sudo systemctl enable --now systemd-timesyncd.service
```

Do not run this command automatically because it may recreate the measured conflict. Every new run profile must recheck the service, boot/time domain, and clock source. Script `verify_clock_profile_v2.py` checks the environment before each run; only a new host-calibrated trace is independent evidence of clock rate.

## Tooling failures retained

- In the first trial batch, `zero_01` PASSed; `zero_02` was incorrectly rejected by the guard at tick 10001 **before runtime**, and the remaining eight runs were NOT RUN. `zero_qualification_outcomes.json` retains the original FAIL. The new guard checks effective rate (`tick` and scaled frequency, HZ 100) and does not require tick to equal exactly 10000. Seven normal/bad cases and three malformed cases PASSed in `clock_profile_contract_validation.json`. The 0.1% environment screen does not change the 300ms/.85s motion limits.
- `arc_01` supplied duration 0.8s while the synthetic harness limit was 0.5s: it was rejected before simulator startup, arm, and motion. `arc_02` used the existing 0.5s limit. `arc_01` was not relabeled.
- `fixture_preflight_01` had an incorrect partition prefix and was rejected before runtime. After correcting the launcher prefix, only `fixture_preflight_02` was used as the receipt for the diagnostic-bridge profile.
- E-stop auditor v1 confused a trace-callback timestamp with a `Clock::now` sample taken after tracing; source `OnStopEvent` lines 312–314 proves these were two different events. v2 used the wrong worker-cap key for the synthetic run. All failures/scripts are retained; v3 checks timestamp order and the correct schema. No raw run or stop threshold was changed.
- The UNC script execution-policy error from the initial measurement run is preserved; execution policy was not changed. The task-created script was run from local Temp.

## Bounded qualification on the corrected configuration

The validation-world profile uses the stock ROS Jazzy bridge and an isolated UDP loopback command bridge, world `open-validation-00-00`, and 20Hz LiDAR; the fault-fixture profile uses the existing diagnostic bridge and `motion_safety_fixture`. The two profiles have separate receipts/hashes, and their runs are not combined into one batch. Production source did not change between these qualification runs; the auditor rechecked source and mapped-plugin hashes.

### Startup, ownership, and zero-only

`qualified_zero_01`…`qualified_zero_10`: **10 PASS / 0 FAIL / 0 NOT RUN**. Total 1237 final commands, all zero; maximum watchdog lease age 143.537ms. Each run explicitly armed exactly once, had fresh downstream source status in the same epoch, verified owner GID/PID/start/boot, and one clock source. E-stop/abort was observed; there was no re-arm. Gazebo stopped cooperatively from the update thread; the writer joined/completed, dropped=0, and no forced SIGTERM/SIGKILL occurred.

The fault-fixture profile had a separate preflight `fixture_preflight_02`: 1s zero-only arm, native independent abort/readiness, publisher ownership, and fresh sensors PASS. SAC `fixture_policy_readiness_01`: 17 candidates, 4 nonzero candidates, **0 arm operations, all final commands zero**, trace complete, no expiry. This is disarmed readiness, not motion acceptance.

### Actual movement and stopping

Caps remained `.02 m/s`, `±.04 rad/s`. Synthetic validation arc `.5s`; policy windows at most `.8s`. Every result below includes a nonzero final command and displacement measured from Gazebo/odometry, not just a command log.

| Run | Verified stopping mechanism | Gazebo | Odometry | Result |
|---|---|---:|---:|---|
| arc_02 | Scheduled stop, bounded synthetic arc | .016734 s | .019163 s | PASS |
| ppo_01 | Policy command deadline | .034992 s | .207192 s | PASS |
| sac_01 | Policy command deadline | .026390 s | .207634 s | PASS |
| fixture_moving_stop_01 | Correlated immediate E-stop request | .010532 s | .033138 s | PASS |
| fixture_bounded_navigation_01, SAC | Correlated immediate E-stop request | .026012 s | .053767 s | PASS |
| fixture_timeout_01, SAC | Inference worker SIGSTOP → stale_command | .197447 s | .241749 s | PASS |
| fixture_sensor_loss_01, PPO | LiDAR bridge SIGSTOP → stale_feedback | .289301 s | .360209 s | PASS |

Limits unchanged: `.85s` measured from the actual trigger event to the onset of a stopped interval confirmed using subsequent data; both linear/angular velocity must remain stable, odometry `|v|≤.003m/s`, `|w|≤.005rad/s`, window≥`.20 simulation s` and≥4 samples. Ground truth requires zero wheel targets, drift≤.6mm, and yaw change≤.001rad during the window. Residual displacement≤.04m and residual rotation≤.03rad. The observation dwell is not added to stopping latency; simulation time and monotonic wall time are recorded separately.

SAC stop request: trigger 32862.527334443; callback trace 32862.534171413; status/latch timestamp 32862.534226; ground truth stopped 32862.553346; odometry stopped 32862.581101581. Same boot; receipt of event `sac-bounded_navigation-49960` arrived **before** stopping. Native abort fallback was prepared before arm and acted only after these stopped timestamps. Waiting for lease expiry or a later abort is not counted as a successful E-stop.

Inference/LiDAR faults both produced a zero decision and actual stop **before** independent fallback. Faults were released only after E-stop latch; data recovered without automatic re-arm/nonzero commands. The epoch did not change unexpectedly. Supervisor/command-bridge termination from nonzero motion has not been repeated on the new clock profile; historical tests are retained and are not counted as fresh results.

SAC's direct duration was `.789024s`; goal distance changed `.8→.796637m`. **The goal was not reached.** On the validation world PPO/SAC started with the goal behind and to the left; a few millimeters of forward motion slightly increased goal distance. This window does not establish navigation success or failure. The policy received an 11D observation and candidate/final command traces/hashes are complete, but this remains smoke/fault qualification.

## Causal limits and instrumentation overhead

The pre-correction native diagnostic localized a GIL wait followed by runnable scheduling delay during one publisher gap, using verified PID/TID mapping and CPython ELF/layout. This distinguishes blocked from runnable in that run; it does not prove the cause of other historical runs. The detailed diagnostic probe records a 5ms deadline, GIL holder under mutex, and wall/CPU time; it does not patch installed ROS/Python. Preload probes were used only with diagnostic copies, not in production qualification/motion.

Native bridge callbacks, supervisor actual publish call/return, watchdog receive→lease refresh, and writer completeness were audited. Twist still has no per-message ID: only timestamp windows/local sequences are compared; identical zero payloads are not treated as exact end-to-end message identity. The completed bridge investigation was not repeated. The host reference probe sampled only at 1Hz; no randomized A/B overhead study was run on the corrected environment, so zero overhead or hard real-time behavior on Windows/WSL is not claimed.

## Current regression

`bash ai/evidence/wsl_clock_rate_recovery_20261208/run_regression.sh` uses `/usr/bin/python3`, dependencies from the existing ai_source venv through PYTHONPATH, and existing overlays; nothing new was installed. All commands/exits/durations are retained in `regression/*.result.json`.

- **PASS: 430 pytest**, 1 Matplotlib Axes3D unavailable warning; no tests were excluded. Log `regression/pytest.stdout`, JUnit `pytest.xml`.
- **PASS two ROS packages**: `robot_aplus_description`, `robot_aplus_simulation`, existing build/install roots; `regression/ros_build.*`.
- **PASS: py_compile on 67 files** in `ai/src` and `ai/scripts`; full command in `regression/all_python_compile.json`.
- **PASS: git diff --check**, final check recorded separately after reports were saved.
- **NOT RUN:** Windows/WSL restart to verify persisted environment, prolonged navigation, held-out benchmark, training/tuning, physical hardware.

## Decision and remaining scope

**The current profile's runtime startup/pre-arm blocker is cleared by measurements and 10/10 qualification.** Evidence supports bounded policy motion and the fault cases listed here, not completion of all B1b/Stage C or certification under every laptop load. Longer duration/different caps/world/bridge/renderer require fresh profile-specific gates and nonzero fallback demonstration on the current clock profile. Smoke tests do not constitute goal completion.

The historical 304.510ms/318.592ms/rclpy incidents remain individually UNRESOLVED; uncalibrated timestamps are no longer used to assert a blocking mechanism. No speculative DDS patch, QoS/executor change, or watchdog relaxation was made to mask the history. A simulator/ROS crash, missing trace, or safety trigger outside the expected fault still makes a run FAIL and stops expansion.

Raw root: `ai/evidence/wsl_clock_rate_recovery_20261208/`, including `before/after_settling/verified_runtime/fault_runtime/active_verification.*`, `current_verification_summary.json`, each run/CSV/trace/receipt, checkpoint SHA in run_config/result and the current Git snapshot. Source/document changes from earlier rounds remain uncommitted; no push/merge/main/Overleaf/checkpoint edits.
