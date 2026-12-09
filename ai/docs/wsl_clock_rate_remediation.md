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

Ubuntu explains that guest NTP can conflict with Hyper-V and recommends disabling `systemd-timesyncd` on Ubuntu 24.04 when implicit sync is used: [Ubuntu WSL time synchronization](https://ubuntu.com/wsl/docs/stable/explanation/time-sync/). The symptom on WSL 3.0.5/kernel is also present in [WSL issue 42426](https://github.com/microsoft/WSL/issues/42426); the issue is supporting evidence only, while the measurements on this machine are the basis for the conclusion. An upstream PR is not treated as an installed upgrade.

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

| Run | Verified stop mechanism | Gazebo | Odometry | Result |
|---|---|---:|---:|---|
| arc_02 | Scheduled stop, bounded synthetic arc | .016734 s | .019163 s | PASS |
| ppo_01 | Policy command deadline | .034992 s | .207192 s | PASS |
| sac_01 | Policy command deadline | .026390 s | .207634 s | PASS |
| fixture_moving_stop_01 | Correlated immediate E-stop request | .010532 s | .033138 s | PASS |
| fixture_bounded_navigation_01, SAC | Correlated immediate E-stop request | .026012 s | .053767 s | PASS |
| fixture_timeout_01, SAC | Inference worker SIGSTOP → stale_command | .197447 s | .241749 s | PASS |
| fixture_sensor_loss_01, PPO | LiDAR bridge SIGSTOP → stale_feedback | .289301 s | .360209 s | PASS |
| fallback_supervisor_02 | Supervisor SIGSTOP → downstream watchdog expiry | .311467 s | .336671 s | PASS |
| fallback_bridge_01 | Command bridge SIGSTOP → downstream watchdog expiry | .276607 s | .337303 s | PASS |

Limits unchanged: `.85s` measured from the actual trigger event to the onset of a stopped interval confirmed using subsequent data; both linear/angular velocity must remain stable, odometry `|v|≤.003m/s`, `|w|≤.005rad/s`, window≥`.20 simulation s` and≥4 samples. Ground truth requires zero wheel targets, drift≤.6mm, and yaw change≤.001rad during the window. Residual displacement≤.04m and residual rotation≤.03rad. The observation dwell is not added to stopping latency; simulation time and monotonic wall time are recorded separately.

SAC stop request: trigger 32862.527334443; callback trace 32862.534171413; status/latch timestamp 32862.534226; ground truth stopped 32862.553346; odometry stopped 32862.581101581. Same boot; receipt of event `sac-bounded_navigation-49960` arrived **before** stopping. Native abort fallback was prepared before arm and acted only after these stopped timestamps. Waiting for lease expiry or a later abort is not counted as a successful E-stop.

Inference/LiDAR faults both had a zero decision and actual stop **before** independent fallback. Fault injection was released only after the E-stop latch; data recovered but there was no automatic re-arm/nonzero command. Epoch did not change unexpectedly. New supervisor and command-bridge SIGSTOP-from-nonzero tests were run on this clock profile. Watchdog expired at age 300.601/301.253ms; actual stop occurred before primary E-stop and before native abort fallback. Processes were resumed only after native E-stop ACK, while final commands/targets remained zero, with no automatic re-arm. These are command-silence/hang faults; SIGSTOP is not described as SIGKILL termination; historical termination tests remain separate.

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

**The current profile's runtime startup/pre-arm blocker has been cleared based on measurements and 10/10 qualification.** Evidence supports the bounded policy-motion and fault cases listed here; this does not close all of B1b/Stage C or certify behavior under every laptop load. Nonzero fallback PASSed for supervisor/command-bridge hang. Before increasing duration or changing caps/world/bridge/renderer, profile-specific gates and suitable termination/goal/contact/feedback checks are still required; bounded smoke/fault runs are not acceptance for every configuration. Smoke runs are not counted as goal completion.

The historical 304.510ms/318.592ms/rclpy incidents remain individually UNRESOLVED; uncalibrated timestamps are no longer used to assert a blocking mechanism. No speculative DDS patch, QoS/executor change, or watchdog relaxation was made to mask the history. A simulator/ROS crash, missing trace, or safety trigger outside the expected fault still makes a run FAIL and stops expansion.

Raw root: `ai/evidence/wsl_clock_rate_recovery_20261208/`, including `before/after_settling/verified_runtime/fault_runtime/active_verification.*`, `current_verification_summary_v2.json`, each run/CSV/trace/receipt, checkpoint SHA in run_config/result, and current Git snapshot. Source/doc changes from prior turns remain uncommitted; no push/merge/main/Overleaf/checkpoint edits.

## Fallback requalification after the initial report

A preflighted diagnostic copy of the harness was used, with no production edits: SHA `53d3d2e5e24ccd063de3674425ddde5143721451b2deaa49d1599568eac80e7c`. The parent production harness SHA remains `39fef3bf0112b4a2967c17e16de688af3772f0f724d160d1d644f923a553e65f`. Patch and manifest are retained; production runtime fingerprint and diagnostic SHA are recorded separately, without presenting the copy as unchanged production source.

Faults were injected using pidfd SIGSTOP only against fixture-owned supervisor/bridge processes, after verifying PID/start_ticks/boot; injection occurred after actual odometry and Gazebo motion and before .55s active time. The synthetic producer stopped creating candidates upon injection. Primary E-stop remained targeted at .78s, active window≤.8s, native independent abort at .9s; caps/acceleration/watchdog/stop limits were unchanged. Auditor required actual stopped timestamps from **both Gazebo and odometry** before the primary E-stop. Thus, an additional E-stop was not mistakenly counted as the fallback that stopped the robot.

`fallback_supervisor_01` remains **FAIL** because helper `wait_for_independent_abort` used the first emergency_stop timestamp (primary) to check the later independent-abort deadline, producing a negative delta. Raw values: watchdog expiry 33993.14541438; primary request 33993.485343849; independent deadline 33993.595530093; request 33993.603520564; complete 33993.604773337; native service ACK 33993.604314362. Abort handling occurred 9.243ms after the deadline, within its limit, and no safety violation was observed. Offline metrics: actual stop .268797/.276969s; the run was not relabeled as qualification PASS. Only the diagnostic-copy helper was corrected to check the right transaction/native ACK; the fix does not affect production stop logic.

After the diagnostic correction, `fallback_supervisor_02` and `fallback_bridge_01` both exited 0 and passed the independent raw auditor; Python/Gazebo traces were complete/dropped=0, bridge frames continuous, and cooperative shutdown clean. Ages 300.601/301.253ms are **expected expiry caused by deliberate command loss**, not a nominal pre-arm fault. No expiry was observed before arm or outside the injected fault. The 300ms limit is unchanged: the plugin checks for expiry on the next update.

Evidence: `bounded_fallback_v2_failure_analysis.json`, `bounded_fallback_diagnostic_v2.patch`, `verify_bounded_downstream_fallback_v3.py`, `audit_downstream_fallback.py`, each `fallback_*/fallback_injection.json`, `fallback_result.json`, CSVs, native/supervisor/bridge traces, and `downstream_fallback_audit.json`. All v1/v2 failures and the old copy are retained. Regression 430 PASS/two ROS builds still correspond to the production fingerprint; only diagnostic/evidence artifacts were added after that regression.

## Final Git and environment snapshot

`feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; main remains `063012aa6fc618045ee6b0875ef1aaf56db14306`. **19 tracked modified, 229 untracked status entries, 0 staged** (Git groups untracked entries by directory; this is not the raw file count). No commit/push/merge. `git_status_exact.txt`, `git_state_final.json`, `git_diff_stat_final.txt`, and `tracked_changes_final.patch` preserve the status/patch. Earlier changes were not deleted.

Final QPC comparison after fallback: 34.415572s host / 34.416562s MONOTONIC, rate error +28.78ppm; interval bounds are retained in `final_reference.analysis.json`. Service remains inactive/disabled. These runs left no Gazebo, command bridge, supervisor, policy worker, or clock probe. Historical observers were not stopped. Checking that services/processes exist does not replace an integration test after reboot.

## Direct timing and final review

The 10 nominal zero-only and two policy-smoke runs now contain 2917 publish-return records; maximum actual publish operation was 12.464967ms, and maximum publish-start interval was 100.204472ms. Deliberate SIGSTOP faults are excluded from nominal statistics. `nominal_publish_timing_summary.json` preserves each run and its boundary. These values do not prove a bounded worst-case latency for every future publish.

ChatGPT was consulted in the conversation/profile specified by the user; its response/disposition are in `chatgpt_review_snapshot.json` and `chatgpt_review_disposition.md`. The review agreed with the same-boot/profile limitation and did not replace source-of-truth or user authority. Abrupt process termination/launch lifecycle and absolute-deadline verification for longer pilots still need checks against the correct contract before extending duration; the full B1b/Stage C cannot be closed by this smoke batch alone.

## Blocker acceptance closure update

Two abrupt SIGKILL cases now PASSed containment: supervisor .272211/.300252s; bridge .312623/.327221s (Gazebo/odometry). pidfd exit was observed 10.095ms and 4.770ms after the request, respectively, before expiry at 300.279/300.560ms and before actual stopping. No target restart; native controller/sensor recorders remained active; no forced cleanup kill. The killed process trace tail is recorded as UNOBSERVED and is not called a nominal trace-completeness PASS. Details are in `abrupt_termination/verified_outcomes.json` and each `termination_independent_audit.json`.

The original negative-yaw requirement also newly PASSed on the validation-world profile: 0m/s, −.04rad/s, .5s; yaw change −.009372rad, actual stop .015686/.023288s, no forward drift. The initial arc-specific auditor FAIL due to hardcoded +v/+w is retained in `negative_yaw_01.audit.log`; the negative-spin auditor checks the plan recorded before runtime, while all other freshness/owner/trace/stop gates remain unchanged. The robot was not rerun to conceal the auditor error.

[Current status, blocker-closure scope, and remaining navigation work](policy_integration_gate_status.md). `blocker_completion_audit.json` maps 22 requirements to real artifacts. No pilot duration extension or new production change occurred after regression 430 PASS; blocker closure is not used to claim Stage C completion.
