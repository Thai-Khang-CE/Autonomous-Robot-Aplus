# B48–B49: closed-loop fault recovery

**No further fault injection was run while the policy was moving.** The SAC pre-arm gate failed, so subsequent runs stopped, as required by the rule not to continue to another policy or scenario after a safety-gate failure. There are no new sensor-loss, inference-failure or emergency-stop results for SAC 0,8 s.

Existing evidence from B1b and B38–B44 is preserved:
- [Previous PPO sensor loss](../evidence/controlled_navigation/ppo_sensor_loss3.log): the robot moved then stopped in 0,120 s by pose and 0,130 s by odometry; status `stale_feedback`.
- [Previous PPO inference timeout](../evidence/controlled_navigation/ppo_timeout_run5.log): stopped in 0,190 s by pose and 0,232 s by odometry; `stale_command`.
- [Previous short SAC emergency stop](../evidence/controlled_navigation/sac_estop2.log): stopped in 0,018 s by pose and 0,035 s by odometry.
- [PPO 0,8 s stop event B38–B44](../evidence/stop_latency/ppo_original_rerun/event_timeline.json): watchdog received the identified event before lease expiry; pose 0,024 s and odometry 0,051 s.
- [Supervisor loss](../evidence/stop_latency/fallback_supervisor.log) and [bridge loss](../evidence/stop_latency/fallback_bridge.log) after the watchdog change: fallback `expired` still stopped from nonzero velocity in 0,337 s and 0,286 s by odometry.

These historical values are evidence of their individual runs; they **do not** count as PASS for unexecuted B48–B49 fault cases. The current SAC run kept the robot stationary through the clock-rewind latch; this is fail-safe behavior but does not explain the rewind source. Raw `/clock` and reception timestamps for each sample must be recorded to distinguish duplicate/backward clock sources from startup, followed by pre-arm re-verification in a newly approved run before permitting movement.
