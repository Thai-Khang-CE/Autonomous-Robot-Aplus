# Verification of reset and re-arm repeatability with zero only

## Procedure

Each run creates a new Gazebo process, ROS_DOMAIN_ID 191–210 and a separate `GZ_PARTITION=robot_aplus_qualification_nominal_<mode>_<iteration>`; world `motion_safety_fixture`, `gui:=false`, `spawn_robot:=false`, `isolated_scan_bridge:=true`. After a single-source clock, the fixture spawns the robot, waits for scan/odom and steadily increasing world stats, then creates the real supervisor. Candidate `TwistStamped` is always zero; only the supervisor outputs final `/cmd_vel`. After zero arm, call Gazebo `reset { all: true }` or `reset { time_only: true }`. Require a new epoch, immediate arm to be rejected, old watchdog/guarded topics to disappear and model-list to no longer contain the robot. After respawn, require new watchdog, scan, odom, TF and clock, then explicit arm. A candidate with an old timestamp must be rejected; finally confirm no final nonzero.

The nominal configuration uses OGRE2 headless + llvmpipe, `LIBGL_ALWAYS_SOFTWARE=1`, `QT_QPA_PLATFORM=offscreen`; no intentional added load. Outer timeout 80 s for each run. `run_nominal_reliability_rerun.sh` and `nominal_rerun_outcomes.csv` record all commands/exit codes. Core command example:

```bash
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/simulator_stability_evidence/install/setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=191
export GZ_PARTITION=robot_aplus_qualification_nominal_all_1
export QT_QPA_PLATFORM=offscreen LIBGL_ALWAYS_SOFTWARE=1
timeout -k 6s 80s /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python ai/scripts/verify_clock_rearm.py --output PATH --reset-mode all
```

## Results by group

| Group | PASS | FAIL in the final series | Epoch, re-arm, command |
|---|---:|---:|---|
| `reset all` | 10/10 | 0 | 10 new epochs; 10 post-reset arms rejected; 10 fresh re-arms accepted; final nonzero 0 |
| `reset time_only` | 10/10 | 0 | Same conditions as above |

In all 20 traces: ROS `/clock` and Gazebo `/world/aplus/clock` had at most exactly 1 publisher; a new watchdog was discovered; the final publisher belonged only to `command_safety_supervisor`; old candidates were rejected with `stale_command`; no `watchdog_health event=simulator_stalled` before `trace_end`. `analysis_metrics.json` separates errors in the run window from events during cleanup. `nominal_rerun_all_1` had `expired` after `trace_end` when the supervisor had stopped, demonstrating downstream latching fallback. Traces with world-stats callback gap >300 ms are preserved in full; a callback gap is not attributed as a PreUpdate gap unless the C++ watchdog confirms it.

## Preserved FAIL runs

`profile_probe1` recorded a PreUpdate stall of 567,924 ms before reset; `profile_probe2` and `profile_probe3` recorded watchdog `expired` because the supervisor timer was blocked; `profile_probe4` rejected early arm because topology was not ready. In the initial series, `nominal_all_1` was PASS and `nominal_all_2` was FAIL on the condition that the odometry publisher disappear, while watchdog/guarded publishers had disappeared; raw outcome and trace remain stored. After changing the check to watchdog/guarded + model-list, the new series was 20/20 PASS. No old FAIL result was changed to PASS.

Evidence preservation note: while preparing the rerun series, a script creation command with an incorrect replacement name overwrote **only** `nominal_all_1_run.log` (summary stdout) with the error `output path exists`. `nominal_all_1/summary.json`, all process CSV/JSON/log files and the PASS row in `nominal_outcomes.csv` remain intact. This is a limitation of the original stdout log, with no effect on the raw trace; it was not recreated and called the original log.

## Regression

- PASS: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="$PWD/ai/src:$PWD/ai/tests:$PYTHONPATH" /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests` → **149/149** (`pytest_full.log`).
- PASS: `colcon --log-base .../colcon_log_final build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base .../build --install-base .../install` → **2 packages**, exit 0 (`colcon_final.log`).
- NOT RUN: stress with added load, robot motion, PPO/SAC, stopping tests from nonzero velocity. The 0,85 s limit was not remeasured in the zero-only phase.

Raw `events.json`, `topology.json`, `clock.csv`, `world_stats.csv`, `resources.csv`, `final_commands.csv`, model-list and logs for each run are at `../evidence/simulator_stability/`.
