# Stage B1 Report — Controlled Gazebo Integration

Branch `feat/gazebo-policy-adapter`, starting from Stage B0 commit `bf9182d`. Main remains at `063012aa6fc618045ee6b0875ef1aaf56db14306`. Stage A/B0 reports, evidence commands/files and launch, bridge, control source were read. No checkpoints, historical research results or Overleaf changes.

| Task | Status | Result |
|---|---|---|
| B13 | PASS | Checked branch cleanliness, Stage A/B0 history, reports and actual code. |
| B14 | PASS in an isolated environment | One publisher at ROS final, Gazebo public input and Gazebo private DiffDrive input. |
| B15 | PASS zero-only | ROS/DDS and Gazebo Transport transmit zero Twist in four cases. |
| B16 | PASS for analysis | DiffDrive 8.15.0 retains the target, with no timeout found in the reviewed command path. |
| B17 | PASS zero-only | Added a watchdog in the simulator, 300 ms steady lease, latch and zero wheel targets. Both packages built. |
| B18 | PASS for zero-only command path faults, limited evidence for invalid/stale | SIGKILL supervisor/bridge, pause/resume and emergency stop were run in Gazebo. Offline stale/invalid tests PASS. The live probe used two invalid/stale zero candidates and did not isolate the rejection branch. |
| B19 | PASS for the stationary state, NOT RUN for motion | Entity wheel setpoints zero, stationary Gazebo pose and matching odom within tolerance. Dynamics mapping and limits during motion have not been measured. |

**B1b gate not passed.** Stopped after B1a. The simulator remains in zero-only mode. There is no downstream evidence of stopping from an actual motion command, and the baseline currently returns all `+Inf`. [Command path](ros_command_path_verification.md) · [Stop verification](downstream_stop_verification.md) · [Navigation status](controlled_navigation_results.md)

## Commands and results

- Built in a workspace outside the repo with `colcon --log-base …/build-log build --base-paths repo/src --build-base …/build --install-base …/install`. Both packages built successfully, exit 0.
- Ran `timeout -k 12s 65s python ai/scripts/verify_gazebo_command_path.py --phase <phase> --output <dir>` for `supervisor_loss`, `bridge_loss`, `pause`, `emergency_stop`. The final four cases exited 0. One initial bridge probe exited 1, after which the warm-up approach was corrected and it was rerun.
- Ran `timeout 150s python -m pytest -o addopts= -p no:cacheprovider -q` with Jazzy sourced, the existing Poetry interpreter, `PYTHONPATH` pointing to branch source and `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`. **117 passed, 12,91 s**, exit 0.
- Raw evidence in `~/robot_aplus_ws/stage_b1_evidence/`. Includes the build log, four phase logs, watchdog telemetry, Gazebo Twist echo, before/after pose and pytest log.
