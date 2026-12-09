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


## Cập nhật cuối B1b — 2026-12-06

Zero-only startup/prearm mới đạt 10/10 PASS; fresh arc emergency-stop đạt 0.0117 s Gazebo, 0.0343 s odometry. SAC checkpoint run đã được phép sau các gate này, nhưng kết quả **FAIL**: policy phát candidate nonzero, supervisor không phát final command nonzero, robot không di chuyển, và `rclpy._take_subscription RuntimeError` xảy ra ở supervisor và worker. Có correlated stop/wheel targets zero. Không chạy PPO hoặc navigation mở rộng sau failure. Stage B1b overall chưa hoàn thành, Gate policy motion BLOCKED. Historical failures chưa giải thích. Stage C chưa có định nghĩa trong source checklist/handoff hiện có.


## Cập nhật chuyển động trên cấu hình loopback

[Chuỗi kiểm định B1b mới](loopback_motion_acceptance.md) đã đạt preflight, moving-stop, SAC và PPO ngắn trên cấu hình loopback. SAC và PPO tiến về đích nhưng chưa tới đích.
