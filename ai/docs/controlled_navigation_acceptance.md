# B45–B50: Stage B1b acceptance decision

**Current decision as of 2026-12-08:** the integration/startup blocker has been cleared through 22 evidence-backed checks; 10/10 zero-only runs, bounded PPO/SAC/fault checks, and supervisor/bridge SIGSTOP and SIGKILL checks all passed within their stated scope. [Current gate status and raw evidence](policy_integration_gate_status.md). Full goal navigation/Stage C is not complete; the statuses and failures below are historical and have not been relabeled.

**Decision: DO NOT ACCEPT B1b completion in this round.** SAC 0.8 s did not pass the fresh-data pre-arm gate; longer PPO/SAC and moving-fault tests are therefore NOT RUN. The original 0.85 s stop limit is neither changed nor relaxed.

| Item | Status | Evidence |
|---|---|---|
| B45 inspect commit/source/evidence | PASS | HEAD `e08c157`, initially clean working tree; stop-latency reports, supervisor/watchdog source and raw events read. |
| B46 event correlation and threshold | PASS within existing evidence | PPO 0.8 s and B38–B44 fallback traces exist; `STOP_TIME=0.85` unchanged. |
| B47 SAC 0.8 s | **FAIL pre-arm**; motion/stop NOT RUN | Worker `invalid_clock → clock_rewound`; no sufficiently fresh nonzero candidate, no arm; stationary pose. [Log](../evidence/controlled_policy_navigation/). |
| B48 duration expansion | NOT RUN | B47 gate failed; no longer PPO or SAC. |
| B49 new goal/fault cases | NOT RUN | No goal-directed trajectory, new stop event or moving fault injection. |
| B50 regression/build/review | PASS | `134 passed in 17.96s`, 2-package build in 1 min 52 s; `git diff --check` PASS. |

Actual test command: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q ai/tests`. Build command: `colcon --log-base /home/nvviet05/robot_aplus_ws/controlled_policy_evidence/colcon_logs build --packages-select robot_aplus_description robot_aplus_simulation --base-paths src --build-base /home/nvviet05/robot_aplus_ws/controlled_policy_evidence/build --install-base /home/nvviet05/robot_aplus_ws/controlled_policy_evidence/install --event-handlers console_direct+`. Raw stdout, launch/worker/supervisor/watchdog logs, pose CSV, tests and build logs have a [SHA-256 manifest](../evidence/controlled_policy_navigation/SHA256SUMS). Earlier B1b/B38 evidence is unchanged.

Unresolved risk: the rewinding `/clock` source was not captured raw, so startup, duplicate publishers and receipt ordering cannot be distinguished. Clock latch must not be bypassed merely to obtain motion. There is no SAC 0.8 s stop-latency measurement, longer test, contact-sensor test or benchmark. No training, hardware, checkpoint/Overleaf edit, push, merge or `main` change occurred. This round only adds documentation/evidence copies; no new commit was requested.

## Latest status — zero-only gate PASS, SAC policy FAIL

An independent batch after parser/domain correction achieved **10/10 zero-only PASS**, followed by a short arc stop PASS within the original limits. SAC 0.8 s armed correctly but policy output did not become final commands: 11 nonzero candidates, 0 nonzero final commands, no measured robot motion; worker and supervisor both recorded `rclpy._take_subscription RuntimeError`. The watchdog retained zero targets and a correlated stop event was recorded. **Controlled policy navigation was not achieved; Stage B1b is incomplete.** PPO/longer SAC/navigation/goal completion/benchmarks are NOT RUN; SAC did not reach its goal. Historical watchdog 304.510 ms and publish latency 318.592 ms remain UNRESOLVED. Raw evidence: `../evidence/b1b_motion_gate_2026-12-06/`; details: `sac_motion_qualification.md`.

## Gate 1 verification update

[Gate 1 decision](policy_integration_resolution_2026-12-06.md) records short-motion results within the stop threshold and why Gate 1 remains BLOCKED.

## Motion update on the loopback configuration

The [new B1b qualification sequence](loopback_motion_acceptance.md) passed preflight, moving-stop, short SAC and PPO on the loopback configuration. SAC and PPO progressed toward the goal but did not reach it.
