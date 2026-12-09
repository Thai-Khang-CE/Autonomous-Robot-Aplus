# Gazebo simulation stability analysis (B69–B74)

## Scope and evidence

Only the Gazebo fixture `motion_safety_fixture.sdf`, the dynamic robot `robot_aplus`, and zero candidate and final commands were used. Each run had its own ROS_DOMAIN_ID and GZ_PARTITION. Uncommitted changes and B57–B68 evidence were preserved; copies of the pre-edit diff and untracked files are outside the repo at `/home/nvviet05/robot_aplus_ws/simulator_stability_evidence/preexisting_*`. Neither the watchdog threshold of 300 ms nor the emergency-stop threshold of 0,85 s was changed.

New traces include `clock.csv` (monotonic wall and sim), `world_stats.csv` (sim/real/RTF/paused/iteration), `resources.csv` (PID, start ticks, CPU, RSS, thread, scheduler wait, remaining RAM, CPU PSI), `topology.json` (publisher count), `events.json`, Gazebo/plugin/supervisor logs, `final_commands.csv`, model-list, and reset service results. See `../evidence/simulator_stability/`.

## Reproduced and classified failures

| Trace | Direct observation | Conclusion |
|---|---|---|
| `profile_probe1` | The C++ watchdog in Gazebo PID 19290 recorded `simulator_stalled`, `gap_ms=567.924`, `paused=0`, `sim_ns=4521000000`; world-stats stopped for approximately 0,611 s; RSS rose approximately 185→625 MiB, thread count 8→39, and the log showed `gz-rendering-ogre2` loading. | Gazebo PreUpdate was interrupted during robot/LiDAR renderer initialization. This was neither an intentional pause nor merely ROS bridge delay. Correlation with the renderer is strong, but there is no stack trace identifying the precise internal call. |
| `profile_probe2` | When the supervisor was created before/just as the renderer became active, `RosPolicyInputs.snapshot()` synchronously called Gazebo `topic_info`: the `gazebo_graph_ms=1938.336` phase alone and 1940.457; total snapshot 2405.985/2355.680 ms. The new watchdog `expired` after 300.148 ms without zero. | Synchronous topology queries blocked the supervisor timer, separately from the PreUpdate stall. |
| `profile_probe3` | Moving queries to a Python thread still produced `tick_gap_ms=391.047`, while snapshot took only 0.326 ms; world stats kept advancing, and watchdog `expired` after 300.087 ms. | The thread did not sufficiently isolate the Python/Gazebo binding from the timer; the data is consistent with GIL contention or thread scheduling, but this has not been proven by a profiler. |
| `profile_probe4` | After process isolation, the watchdog neither stalled nor expired; early arm was rejected because the topology cache did not yet contain publisher counts. | Discovery takes time; arm rejection is fail closed. The fixture waits and retries within limits, without lowering clock criteria. |
| Old `nominal_all_2` | Reset destroyed the watchdog and guarded topic, and the robot disappeared from model-list, but the Gazebo odometry endpoint remained in discovery; the test required the odom publisher to disappear and therefore timed out. | The lifecycle test FAIL was due to an overly strict requirement for the surviving odometry endpoint; the raw FAIL is retained. The corrected test confirms watchdog/guarded topic disappearance and robot absence from model-list. |

In the `simulator_stalled` traces, `paused=0` and there are no pause/resume events. C++ reports directly inside Gazebo, so ROS bridge latency alone cannot explain the PreUpdate incident. After renderer initialization, world stats can continue while the supervisor is blocked; that is a supervisor-thread problem, rather than the Gazebo server stopping. CPU/RAM/PSI data do not indicate system resource exhaustion; rendering runs on llvmpipe, and short-term load can still cause interruptions. Resets run within one Gazebo PID per fixture; reset removes the dynamic robot's plugin and the respawn procedure creates a new plugin.

## Minimal fixes

1. The fixture starts the supervisor only **after** the robot, scan/odom, and world stats have stabilized. During renderer initialization there is no `/cmd_vel` owner, the watchdog is `awaiting_command`, and the robot is not armed. After reset, the fixture stops the old supervisor, confirms that the old owner has disappeared, spawns a new robot/watchdog, waits for fresh data, then starts a new supervisor and calls arm explicitly.
2. `RosPolicyInputs` still checks for exactly one ROS and Gazebo `/clock` source, but performs `topic_info` in a separate probe process. The timer loop only reads a cache with a monotonic timestamp; a cache older than 0,4 s, parser error, dead process, or count other than 1 all yield `clock_publisher_count=0` and reject arm. Sim timestamps are not used to calculate wall deadlines.
3. C++ watchdog and supervisor health logs allow correlation of monotonic wall, sim time, PID/entity, gaps, and pause state. The C++ `timeout_` threshold of 300 ms is unchanged.

This is a lifecycle/safety-check-path remediation; it does not claim to have completely eliminated pauses during renderer initialization. `nominal_rerun_all_2` still has a gap of 1,0447 s between two world-stats callbacks while unarmed, with sim advancing only 0,001 s. The zero-only test waited through this phase before allowing arm. The short zero-only result does not establish stability for prolonged motion tests.
