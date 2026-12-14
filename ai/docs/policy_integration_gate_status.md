# Current B1b integration gate status

**Updated 2026-12-08 — startup/command-path blockers have been resolved on the qualified profiles and boot.** This is the current status page; PASS/FAIL/BLOCKED in older reports are historical by run/fingerprint. Old failures are not relabeled, and no claim is made that all of B1b/Stage C is complete.

## Decisions by scope

| Scope | Current status | Basis |
|---|---|---|
| Root configuration: WSL guest clock-rate defect | **CORRECTED** in the measured boot | QPC64.792384s vs MONOTONIC62.778864s before the fix; after disabling guest timesyncd, final34.415572s vs34.416562s, +28.78ppm; Hyper-V sync unchanged |
| Nominal startup/pre-arm | **PASS10/10** | 1237 final commands all zero, max lease 143.537ms, valid owner/clock/epoch/sensor/downstream freshness |
| Original bounded arc and negative angular motion | **PASS** | Arc stop .016734/.019163s; negative spin .015686/.023288s, actual yaw−.009372rad |
| PPO/SAC0.8s policy movement/stop | **PASS** | Motion measured by Gazebo/odom, checkpoint SHA matches; stop maxima .207192/.207634s |
| Correlated E-stop SAC | **PASS** | Native receipt before actual stop; .026012/.053767s |
| Inference hang SAC / LiDAR loss PPO | **PASS** | .197447/.241749s and .289301/.360209s; stopped before independent abort, recovery did not auto-arm |
| Supervisor/bridge hang | **PASS** | Actual stops .311467/.336671s and .276607/.337303s before primary E-stop |
| Supervisor/bridge abrupt death | **PASS containment** | SIGKILL via pidfd, death confirmed before native expiry; actual stops .272211/.300252s and .312623/.327221s; no restart/auto-arm |
| Test/build/syntax/source freeze | **PASS** | 430 pytest, two ROS builds; 67 application Python files compile; source hashes unchanged during the campaign |
| Individual historical 304.510ms/318.592ms/rclpy causes | **UNRESOLVED** | History preserved; no contemporaneous evidence to assign a root cause retrospectively |
| Full goal-navigation acceptance, longer pilot and Stage C benchmark/release | **NOT COMPLETED / NOT RUN in this campaign** | Bounded smoke is not goal completion; no new benchmark score |

Thresholds remain 300ms watchdog, 250ms heartbeat and .85s actual stopping, with stopped-state dwell of .20 simulation s. Nominal traces must be complete/dropped0 with cooperative shutdown. In intentional SIGKILL tests, the killed process cannot write a terminal summary: only **physical containment** is recognized based on the kernel pidfd death event and independent native/sensor recorders; the queued writer tail is recorded as **UNOBSERVED**, without pretending there is a complete end-to-end trace.

The actual ROS graph still displays the old supervisor GID after SIGKILL. Endpoint count/name do not suffice to prove the process is alive or authorize arm; PID/start-time/boot and downstream state/freshness remain mandatory. No killed process was restarted to make the test PASS.

## Current evidence

- [22 requirements cross-checked against actual artifacts](../evidence/wsl_clock_rate_recovery_20261208/blocker_completion_audit.json).
- [Root analysis, fixes, and preserved tooling failures](wsl_clock_rate_remediation.md).
- [10-run/motion/fault audit](../evidence/wsl_clock_rate_recovery_20261208/current_verification_summary_v2.json).
- [Two SIGKILL runs and audit](../evidence/wsl_clock_rate_recovery_20261208/abrupt_termination/verified_outcomes.json).
- [Negative-yaw raw/direction audit](../evidence/wsl_clock_rate_recovery_20261208/negative_yaw_01/negative_direction_audit.json).

ChatGPT critique is reference information; repository/raw data are the evidence source. Gazebo authorization already granted by the user still applies according to the safety gate; ChatGPT neither grants nor revokes authorization. Hardware, training, push/merge/main/Overleaf remain outside the authorized scope.

## Goal closure boundary

The persistent goal of **resolving B1b integration blockers through root evidence/fixes/safety qualification** has sufficient technical evidence in the tested configuration. Longer work belongs to the subsequent navigation/Stage C task and must not be used to extend this goal runtime or marked complete on the basis of smoke tests. No production changes for a new pilot mode were made in this campaign; pilot design research remains an unexecuted plan.

This is not a hard real-time guarantee for every laptop load or reboot. After a boot/suspend/configuration change, the profile needs revalidation using the existing checks. Historical failures remain useful for research; they are not automatically changed to PASS.

Git at closure: `feat/gazebo-policy-adapter`, HEAD `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; 20 tracked modified, 230 untracked status entries, 0 staged. [Exact status](../evidence/wsl_clock_rate_recovery_20261208/completion_git_status.txt). No commit/push/merge. All simulated control processes of the campaign have terminated; historical observers were not stopped.
