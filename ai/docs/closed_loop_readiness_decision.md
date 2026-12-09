# Readiness decision after B75–B80

**Current decision as of 2026-12-08:** the integration/startup blocker has been cleared through 22 evidence-backed checks; 10/10 zero-only runs, bounded PPO/SAC/fault checks, and supervisor/bridge SIGSTOP and SIGKILL checks all passed within their stated scope. [Current gate status and raw evidence](b1b_gate_status.md). Full goal navigation/Stage C is not complete; the statuses and failures below are historical and have not been relabeled.

## Current status after SAC 0.8 s

**B1b BLOCKED.** An independent zero-only batch achieved 10/10 and arc-stop PASS, but the controlled SAC run FAILED: 11 nonzero candidates, 0 nonzero final commands, no motion/goal completion; supervisor and worker recorded
rclpy._take_subscription RuntimeError. No PPO/retry/long navigation followed the failure. Historical 304.510 ms and 318.592 ms causes remain UNRESOLVED. Stage C is **BLOCKED / NOT RUN** because no task definition exists. Details and raw evidence: [SAC report](sac_motion_qualification.md) and ../evidence/b1b_motion_gate_2026-12-06/.

## Earlier preflight decision (historical; superseded by the newer status above)

**BLOCKED at Gate 1; SAC 0.8 s is not permitted.** The short arc stop PASSED using actual pose/odometry, but updated zero-only preflight FAILED because the supervisor crashed in rclpy subscription take and unique `/cmd_vel` ownership was not satisfied. The mandatory-stop rule was applied immediately: no automatic retry, SAC startup or navigation expansion.

| Item | Status | Evidence |
|---|---|---|
| Safety source, clock, watchdog and checkpoint reviewed | PASS | source, B69–B74, SAC hash in manifest |
| Initial zero-only preflight and independent abort | PASS | `policy_preflight`, `stop_preflight` logs |
| Moving arc stop on current source | PASS | 0.004883 s Gazebo; 0.020424 s odom; threshold 0.85 s |
| Updated preflight before SAC | **FAIL** | supervisor `RuntimeError`, owner assertion; watchdog `expired`, wheels zero |
| SAC worker candidates, SAC motion and SAC stop | **NOT RUN** | Gate 1 unmet; no worker or arm in the failed session |
| SAC goal reaching, longer navigation, benchmark | **NOT RUN** | Out of scope and unauthorized |
| Python regression | PASS | 149 passed in 5.62 s, `regression/pytest.log` |
| ROS build | PASS | 2 packages, `regression/colcon.log` |
| Push/merge/main/Overleaf/checkpoint edit | NOT RUN | Not performed |

Uncommitted changes are limited to harness `verify_policy_navigation.py`, `.gitattributes`, three reports and new evidence. The harness adds a 0.60 s limit from supervisor arm with 0.70 s abort, clock/epoch tracing and post-stop ownership checks, but these are not verified with SAC. Identify the subscription crashing the supervisor, capture `/cmd_vel` endpoints at failure, then perform **zero-only preflight** in a new session after correction. Only a PASS gate supports considering SAC motion under fresh approval; an arc PASS alone does not establish SAC safety.

Raw data: `../evidence/sac_motion_qualification/`. No commit, push or merge occurred in this round.

## Update after 10/10 zero-only and one SAC test — 2026-12-06

Fresh zero-only readiness qualification **PASS 10/10** (manifest `2e5474ab82cc78b64273291cf81a54b8dbb79b02cbc07c5cebcc6bb77878a8ee`); an arc stop on the current source/binary PASSED at 0.0117 s by pose and 0.0343 s by odometry. One subsequent bounded SAC policy test **FAILED**: 11 nonzero candidates but 0 nonzero final commands, no displacement and generic rclpy subscription-take tracebacks in both supervisor/worker. Watchdog/emergency stop retained zero targets and the correlated stop path was observed. Testing stopped immediately at the safety gate; PPO, SAC retry and longer navigation are **NOT RUN**. Overall Stage B1b is **BLOCKED**. See [SAC report](sac_motion_qualification.md), [10-run qualification](prearm_10_run_qualification.md) and raw evidence `../evidence/b1b_motion_gate_2026-12-06/`.

Stage C has no defined scope/checklist in the repository or available handoff documents; see `stage_c_scope_inventory.md`. Do not invent Stage C content or claim completion.

## Latest bounded-motion decision (2026-12-08)

The prior SAC no-motion run remains a historical **FAIL**, but its measured immediate cause (642.668 ms CLI arm transaction exceeding the 0.5 s window) is addressed for the tested configuration by a pre-warmed native Gazebo service client. Reverified positive/negative arcs and one SAC bounded policy run produced actual pose/odometry motion and stopped under 0.85 s with watchdog limits unchanged. The SAC smoke did not improve goal distance or reach the goal. Thus the bounded policy motion/stop gate is **PASS for this fingerprint**; goal navigation, PPO on the same fingerprint, policy-active fault injection in this cycle, and extended runs are **NOT RUN**. Historical 304.510 ms watchdog expiry, 318.592 ms publish delay, and subscription RuntimeError remain **UNRESOLVED**. Stage C motion remains **NOT AUTHORIZED**. See [full bounded requalification evidence](b1b_bounded_policy_motion_qualification_2026-12-08.md).

## Update after PPO 0.8 s — integration status (2026-12-08)

The latest bounded PPO 0.8 s run **FAILED** a post-stop harness assertion, not the physical-stop verifier: an old wheel-target sample appeared before the supervisor could publish/propagate zero. Raw-trace reanalysis using the existing acceptance verifier shows stopping within 23.423 ms Gazebo and 19.319 ms odometry, below 0.85 s; no final nonzero command followed the terminal event and targets did not reactivate. The raw run remains **FAIL**; the harness was corrected but confirming integration is **NOT RUN**. Offline reanalysis does not establish B1b completion. Bounded PPO 0.8 s is **BLOCKED/NOT REVERIFIED**; Stage C motion and benchmark remain **NOT AUTHORIZED / NOT RUN**. Historical timing/subscription causes remain **UNRESOLVED**. See [focused report](b1b_ppo_bounded_stop_harness_correction_2026-12-08.md).
