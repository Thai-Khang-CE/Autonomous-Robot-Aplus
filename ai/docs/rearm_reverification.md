# Zero-command-only re-arm verification results

## Results

| Item | Status | Evidence |
|---|---|---|
| Evidence preservation and shutdown check | PASS | Windows/WSL timeline, uncommitted diff/tar copies, SHA-256 |
| One clock source/Gazebo PID per fixture | PASS | fresh_reset_all_timed, fresh_reset_time and rearm_* topology/PID start-ticks; clock publisher max=1 |
| Watchdog loss before or after interruption | PASS | publisher lost after Windows restart/WSL boot; plugin destroy in the same PID immediately after reset |
| Reset all and time_only remove the dynamic model/plugin | PASS | plugin lifecycle logs; model_lifecycle_time has robot_aplus before, absent afterward |
| Reset opens an epoch, clears old data, rejects immediate arm | PASS | rearm_all/rearm_time: initial_arm=true, post_reset_arm=false; supervisor log sim=None/has_inputs=False |
| Controlled respawn, new watchdog, fresh data, new arm | PASS in two fixtures | rearm_all: 97 zero final commands; rearm_time: 107 zero final commands; new_epoch_rearm=true |
| Candidate timestamp from the old epoch | PASS for reset all | rearm_all_stale: stale_command in supervisor log, 133/133 final commands zero |
| No nonzero commands | PASS on fixtures with a supervisor | final_commands.csv: rearm_all 97, rearm_time 107, rearm_all_stale 133; startup FAIL attempts also zero only |
| Repetition under host load | Safe FAIL in three additional time_only attempts | watchdog simulator_stalled before reset, supervisor rejects initial arm; raw FAIL preserved, 300 ms watchdog not relaxed |
| pytest regression | PASS | 146/146 tests |
| ROS build | PASS | robot_aplus_description, robot_aplus_simulation |
| PPO/SAC motion, training, benchmark | NOT RUN | Out of scope |

In three additional time_only attempts, Gazebo PreUpdate did not respond within the 300 ms watchdog limit and latched simulator_stalled before reset. This is a safe rejection, not evidence of incorrect re-arm. One earlier time_only attempt completed with full PASS; the three later attempts encountered simulator_stalled just before arm, even after removing synchronous model queries and reducing the topology measurement frequency. The cause of the PreUpdate pause has not been separately quantified; repeatability under load remains a risk. No motion test was invoked to remeasure the 0,85 s stop limit.

Commands used: python3 ai/scripts/trace_clock_prearm.py --reset or --reset-time-only --output PATH; python3 ai/scripts/verify_clock_rearm.py --reset-mode all or time_only --output PATH; PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=ai/src:$PYTHONPATH /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -q ai/tests; colcon --log-base PATH build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base PATH --install-base PATH. Each fixture sources ROS Jazzy and the built install, sets ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, a separate ROS_DOMAIN_ID and GZ_PARTITION=robot_aplus_qualification_*.

Raw clock CSV, topology/PID, model list, plugin and supervisor logs, commands CSV, stdout PASS/FAIL, Windows events and SHA256SUMS are in ../evidence/watchdog_lifecycle/. No push, merge, changes to main, checkpoints or Overleaf. The SAC motion gate was not opened in this run; the respawn procedure has been demonstrated with zero commands, and still needs reevaluation under load before any motion test.

## Git at the stopping point

Branch feat/gazebo-policy-adapter; HEAD ac19312596b63a0e2b01876a0278751267a72133. No new commit. git status --porcelain=v1 state:

    M .gitattributes
    M ai/scripts/trace_clock_prearm.py
    M ai/src/robot_aplus_rl/ros_command_supervisor.py
    M ai/tests/test_ros_command_routes.py
    M src/robot_aplus_simulation/launch/simulation.launch.py
    M src/robot_aplus_simulation/src/command_watchdog.cpp
    ?? ai/docs/clock_epoch_integration.md
    ?? ai/docs/clock_rearm_acceptance.md
    ?? ai/docs/interrupted_session_recovery.md
    ?? ai/docs/rearm_reverification.md
    ?? ai/docs/supervisor_rearm_verification.md
    ?? ai/docs/watchdog_lifecycle_analysis.md
    ?? ai/evidence/clock_epoch_integration/
    ?? ai/evidence/watchdog_lifecycle/
    ?? ai/scripts/verify_clock_rearm.py

The uncommitted B57–B62 files remain intact; the new diff only adds lifecycle logs, spawn options, tests and reports. No checkpoints or historical artifacts changed.
