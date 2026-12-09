# Robot Aplus — source checkpoint

Source snapshot dated 2026-12-09 on feat/gazebo-policy-adapter. This is work in progress, not a simulation release or Stage C acceptance.

## Contents

Code, configuration, tests and documentation for offline PPO/SAC integration, the ROS 2 supervisor, Gazebo watchdog, clock/epoch/owner verification, Stage C protocol/scenarios/metrics/runner, and the diagnostic harnesses developed during this work. Historical source snapshots under ai/evidence support reproduction and diagnosis; they are not the default runtime. Third_party contains the source inputs for the modified bridge/lifecycle dependencies, with copyright and license headers retained.

New raw data (CSV/JSONL/logs/results), checkpoints, environments, build/install outputs and the core dump remain local. None were overwritten or deleted. Raw data already tracked in the 7 local commits preceding this snapshot remains in history; those commits were not rewritten.

## Measured status at this checkpoint

- 824 pytest PASS; compileall and git diff --check exit 0.
- robot_aplus_description + robot_aplus_simulation build PASS, exit 0.
- Full-stack zero-only 120 simulation seconds with the physics 2 ms validation candidate PASS after correcting status/native-update classification; raw run 01 remains FAIL separately, and replay does not relabel it.
- The native watchdog remains 300 ms wall time and emergency-stop acceptance remains 0.85 s wall time. The new terminal command window closes at arm + 119 sim s; the native hard timeout remains arm + 120 sim s. Apply the window consistently and freeze it before the next benchmark.
- Moving-stop/navigation on physics 2 ms with the new terminal guard had not run at this checkpoint. The RPP candidate is a validation draft only.
- C2 contains only the historical policy samples described in the reports; the benchmark is incomplete. C3 is partial, C4 is NO-GO. Historical 304.510 ms / 318.592 ms / rclpy root causes remain UNRESOLVED.

Read ai/docs/stage_c_current_completion_status.md, terminal_command_window_verification.md and stage_c_sensor_timing_profile_2026-12-09.md. Rebuilding dependency overlays from third_party requires loader/hash/zero-only/safety qualification on the target machine; do not disable guards to run.

The snapshot commit uses author/committer nvviet05 <nvviet05@gmail.com>, with no Co-authored-by trailer. Push targets the feature branch; main and Overleaf remain unchanged.

Git whitespace checks apply normally to runtime code, tests and current project documentation. Archived diagnostic source and third_party are exempt from whitespace lint through .gitattributes to preserve their exact bytes and provenance; no safety test or limit is changed.
