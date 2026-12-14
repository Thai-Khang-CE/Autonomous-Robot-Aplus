# B81–B86: pre-arm runtime gate decision

**FAIL / BLOCKER — stop at Gate 1, SAC motion NOT RUN.** The mandatory 10 consecutive safe zero-only preflights were not achieved: the strict series had **9/10 PASS**, with run 10 watchdog `expired` before stop. The old series had 10/10 exit codes 0 but only 9/10 safety passes because the harness did not check the latch before stop; do not relabel that FAIL as PASS. The original subscription RuntimeError was not reproduced sufficiently to identify its topic; diagnostics encountered a separate SIGSEGV. Therefore the root cause is not confirmed resolved, although separating the recorder corrected service timeouts in the tested sessions.

| Condition | Result |
|---|---|
| Preserve working tree and historical FAILs | PASS; diff/tar backup outside repository, raw B75 and B81 unchanged |
| Single clock/owner in ROS and Gazebo at gate | PASS in 20 sessions with snapshots; raw GIDs/addresses retained |
| Fresh clock, watchdog, sensors and stable zero-only preflight 10 times | **FAIL: 9/10** strict series |
| Safe arm/re-arm after reset | PASS 10/10 zero-only (5 all, 5 time_only) |
| No nonzero publication in traces with CSV | PASS for 20 preflights + 10 re-arms; initial diagnostics lack sufficient CSV to conclude publication |
| Specific subscription causing original RuntimeError | **UNVERIFIED**; original trace lacks topic, exact exception not reproduced |
| Pytest regression | PASS: 149 passed in 13,07 s |
| ROS build | PASS: 2 packages finished |
| SAC/PPO motion, training, benchmark | NOT RUN |

Actual commands: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .../.venv/bin/python -m pytest ai/tests -ra`; `colcon --log-base ... build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation ...`; `timeout -k 12s 85s .../.venv/bin/python ai/scripts/verify_policy_navigation.py --phase preflight --output UNIQUE_PATH`; `timeout -k 12s 80s .../.venv/bin/python ai/scripts/verify_clock_rearm.py --reset-mode all|time_only --output UNIQUE_PATH`. Each run sources ROS Jazzy/build install, sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, a separate ROS_DOMAIN_ID and `GZ_PARTITION=robot_aplus_qualification_*`. Exact shell loops, stdout, CSV and traces: `../evidence/subscription_recovery/`.

Source changes are limited to the harness and read-only clock recorder; supervisor, bridge, Gazebo watchdog, ROS distribution and safety limits are unchanged. A subsequent gate requires simultaneous ROS zero-publication and Gazebo-receipt measurements with independent monotonic timestamps to locate the stage causing the >300 ms gap; add subscription tracing before C take if RuntimeError recurs, then demonstrate 10/10 latch-free preflights in the exact configuration. Do not automatically run SAC after this FAIL. No commit/push/merge or main/Overleaf changes.
