# Static analysis of Gazebo lifecycle after a zero-only run

## Scope and conclusion

This compares source with a collected trace, without rerunning the simulator. Strict zero-only run `postfix_shutdown_qualification_guarded/run_01` **FAIL** because the Gazebo server did not terminate through the existing shutdown path; the harness sent SIGKILL after the 7 s grace expired. The cause inside the server/plugin is undetermined. Gate 1 remains **BLOCKED**.

## Confirmed timeline

Full data in `ai/evidence/postfix_shutdown_qualification_guarded/run_01/launch.log.lifecycle.jsonl`:

1. The process wrapper is GNU `timeout -k 6s -s INT 90s ros2 launch ...`, PID/PGID 665; ROS launch CLI PID 666; boot ID `ea28c212-0d30-44cc-b9fd-3ed571f00fdf`.
2. The harness records `stop_requested`, then sends SIGINT via pidfd to owner CLI PID 666 (`scope=launch_owner`).
3. `launch.log` records ROS launch sending SIGINT to `parameter_bridge`, `robot_state_publisher` and `gz-1`. The ROS children are recorded as clean exit.
4. After 5 s, ROS launch reports that gz-1 has not terminated and escalates to SIGTERM.
5. At the harness's 7 s grace, the process-group snapshot still contains timeout PID 665, launch PID 666, Gazebo PID 718 (`S`). The harness sends SIGKILL; wrapper return `-9`, group empty.

The journal records signal issuance and process state, not a signal-ack from Gazebo. Therefore it does not establish that SIGINT/SIGTERM were handled by the server.

## Finalization path according to source

In `src/robot_aplus_simulation/src/command_watchdog.cpp`, `~CommandWatchdog()` calls `StopTrace()` before logging the `destroy` event. `StopTrace()` marks the worker as stopping, notifies, joins the writer thread, writes summary JSON, then logs `watchdog_trace_summary`. The run has no summary file, no summary stderr and no destroy event. Logger `watchdog.log.lifecycle.jsonl` belongs to the `gz topic -e` process and does not represent the plugin destructor.

## Inference limitations

The current observation cannot distinguish between these cases:

- Gazebo does not reach plugin unload/destructor;
- the destructor begins but writer `join()` or file I/O has not completed;
- another step in Gazebo teardown blocks earlier.

A PID in state `S` at one snapshot does not prove deadlock, lock contention or a specific wait. There is no thread backtrace/futex trace for PID 718 in this run. Therefore this is **UNRESOLVED**; every specific mechanism is only a hypothesis supported by source.

## Decision

- PASS: shutdown cleanup of the supervisor integration run here; 1937 trace records, dropped=0, supervisor exit 0.
- PASS: zero-only command facts in the trace: 472 publish call/return, 114 watchdog receive/refresh, max command age 124.050 ms, correlated stop ack, no watchdog expiry recorded.
- FAIL: strict integration lifecycle; Gazebo received SIGKILL, plugin final summary missing.
- NOT RUN: qualification run_02–run_10, all PPO/SAC motion.
- BLOCKED: Gate 1. Do not modify watchdog/grace or production Gazebo code without a proven cause.

## Official API reference

Gazebo Sim API 8.15 documentation describes `gz::sim::Server::Stop()` as an operation to stop running simulations: [Server Class Reference](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Server.html#_details). This is a server-side API and does not prove that this run's CLI SIGINT path called or completed `Stop()`; the journal only has ROS Launch logs about forwarding and the process remaining alive. This reference does not change the **UNRESOLVED** root cause classification.


## Addendum: diagnostic lifecycle zero-only — 2026-12-06

An actual zero-only attempt ran on a plugin verified through /proc/<pid>/maps and SHA-256 520ce83d922809871fd310513f133635a03364d169e6e356660a1e38a5254fcb. Boot ID ea28c212-0d30-44cc-b9fd-3ed571f00fdf, Gazebo PID 31369, writer TID 31459.

Marker sequence 1–14 complete. Destructor entry at 71565817369397 ns; trace_stop_enter 71565817415475; stop requested 71565817453725; writer stop observed 71565817508444; writer loop exit 71565817524739; join end 71565817721960; summary begin/end 71565817732292 / 71565817984161; trace_stop_return 71565818031305; final marker plugin_destructor_body_pre_close 71565818050252. StopTrace total 0.616 ms, join 0.263 ms, summary write 0.252 ms. No marker error.

The harness sent one SIGINT to launch CLI PID 31317. Grace 7 s unchanged; launch exit 0 within 209.226 ms, process group empty, no escalation or forced kill. Watchdog summary sequence 254/dropped 0/writer joined; supervisor summary 2259/dropped 0/completed.

This attempt did not reproduce the stall. It does not explain or fix historical zero_postfix_04; the cause remains UNRESOLVED. Qualification did not run, Gate 1 BLOCKED. Details are in shutdown_runtime_verification.md and evidence diagnostic_summary.json.

## Native stack of the reproduced hang

The sources are `ai/evidence/prearm_clock_eligible_odometry/run_02/native.log`, `watchdog_lifecycle_markers.jsonl` and `launch.log.lifecycle.jsonl`. Gazebo PID 34643 remained alive 3 s after SIGINT. On the main TID, the signal handler ran while PublishStats was in NodeShared::CheckSubscriberInfo. The handler entered SensorsPrivate::Stop then waited on std::thread::join. Render TID 34727 was at pthread_mutex_lock while destroying GpuLidarSensor. Writer TID 34730 was still waiting on a condition variable, with diagnostic_ready as the last marker. At the 7 s limit, the harness sent SIGKILL, and the launcher returned -9. There is no evidence identifying the mutex owner. The two historical timing events of 304,510 ms and 318,592 ms have no causal explanation yet.

The correction is limited to preflight teardown after correlated stop and endpoint verification. The system calls the Gazebo /server_control service with stop=true in a private partition, checks the acknowledgement and pidfd of the exact Gazebo that loaded the plugin, then sends SIGINT to the launch owner. The 7 s limit includes both steps. If cooperative stop fails, the harness continues cleanup through the independent path and reports an error. The zero-only world fixture has verified the service and actual exit. See `ai/evidence/prearm_clock_eligible_odometry/server_stop_fixture/result.json`. Qualification results are saved separately in `ai/evidence/prearm_cooperative_server_stop/outcomes.json`.
