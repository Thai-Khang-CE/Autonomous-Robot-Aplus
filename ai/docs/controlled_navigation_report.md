# B31–B37: controlled policy navigation report

**Decision: Stage B1b is incomplete; expanded navigation gate FAIL.** The eight negative-yaw/arc Gate 1 safety trials PASS. Four short policy-driven PPO/SAC simulations PASS for real but partial motion and fault stopping. The first 0.8 s navigation-window trial failed the unchanged wall-stop criterion. Motion testing stopped at that point. No completed goal navigation or benchmark claim is supported.

| Task | Evidence-backed status |
|---|---|
| B31 inspect implementation/commits/evidence | PASS; started at \`42f1fb475fee4c0177da1e73857ab0f79ca5baa9\`, clean feature branch. |
| B32 negative yaw and combined envelope | PASS; eight bounded fault-injection trials with odom and Gazebo pose, see [envelope](motion_envelope_verification.md). |
| B33 checkpoint and ROS integration | PASS for isolated fixture: pinned PPO/SAC CPU checkpoints, private candidate topic, sole ROS supervisor and sole Gazebo watchdog command owners, fresh-input arm and independent abort. |
| B34 short policy runs | PASS as partial movement only: PPO and SAC measured independently; see [smoke tests](policy_navigation_smoke_tests.md). |
| B35 traces and model comparison | PASS for recorded traces and explicit 2D/Gazebo cap difference; collision contact sensor NOT RUN. |
| B36 fault injection | PASS for short timeout, sensor loss and emergency stop; **FAIL** for expanded navigation stop timing; see [safety](closed_loop_safety_results.md). |
| B37 regressions/review | PASS offline regression: \`130 passed in 18.65s\`; \`git diff --check\` exit 0. Source and evidence reviewed. |

Commands: two ROS packages were built in an isolated colcon overlay; \`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q ai/tests\` passed. Live probes used unique \`ROS_DOMAIN_ID\` and \`GZ_PARTITION\`, \`timeout -k 12s 100s python ai/scripts/verify_policy_navigation.py --phase ...\`, and fresh no-motion preflight. Raw stdout, trajectories, observations, accepted/candidate commands, watchdog states and SHA-256 file manifest are in [evidence](../evidence/controlled_navigation/). Historical failure attempts and all prior-stage evidence were preserved.

Remaining risks: the longer run hit the two-second downstream arm boundary before the emergency-stop service was observed, and the trigger wall timestamp was not saved on failure. Cold checkpoint loading and ROS timing caused no-motion setup failures on several earlier attempts. A direct collision contact signal, completed goals, obstacle navigation, larger speed envelope and repeatability across hosts are NOT RUN. The 11D scan adapter is a bounded approximation of the numerical 2D sensor; action clipping to 0.02/0.04 changes the trained action scale. This stage supplies no estimate of policy success rate.

No physical hardware, training, checkpoint modification, Overleaf edit, push, merge or \`main\` change occurred. Changes remain local on \`feat/gazebo-policy-adapter\`; no new commit was requested. Further live motion requires a separate safety remediation and successful rerun of the original criterion.


## Final B1b update — 2026-12-06

The new zero-only startup/prearm achieved 10/10 PASS; fresh arc emergency-stop achieved 0.0117 s Gazebo, 0.0343 s odometry. The SAC checkpoint run was authorized after these gates, but the result was **FAIL**: the policy published nonzero candidates, the supervisor did not publish a nonzero final command, the robot did not move, and `rclpy._take_subscription RuntimeError` occurred in the supervisor and worker. Correlated stop/wheel targets were zero. No PPO or expanded navigation was run after the failure. Stage B1b overall remains incomplete, Gate policy motion BLOCKED. Historical failures remain unexplained. Stage C has no definition in the existing source checklist/handoff.


## Motion update on the loopback configuration

[The new B1b verification sequence](loopback_motion_acceptance.md) passed preflight, moving-stop, short SAC and PPO on the loopback configuration. SAC and PPO made progress toward the goal but did not reach it.
