# Windows/WSL interruption and reliability of the previous trace

Before changes, branch feat/gazebo-policy-adapter was at HEAD ac19312596b63a0e2b01876a0278751267a72133; all uncommitted B57–B62 files remained present. The working tree was not reset/cleaned. A binary-inclusive diff and tar backup of untracked files were saved in /home/nvviet05/robot_aplus_ws/watchdog_lifecycle_evidence/; SHA-256 values are recorded in ai/evidence/watchdog_lifecycle/preexisting_backup_hashes.txt. Repository originals remain unchanged.

## Timeline

| Event | Time |
|---|---|
| Windows User32 event 1074: power-off request | 2026-12-01 17:39:36 +07 |
| EventLog 6006: stopped | 2026-12-01 17:40:08 +07 |
| Next Windows boot | 2026-12-01 20:42:25 +07 |
| WSL boot of the trace-recording session | approximately 2026-12-02 07:39 +07 |
| Previous reset all trace, events/topology/launch files | 2026-12-02 09:35:40 +07 |
| Previous reset time_only trace | 2026-12-02 09:36:39 +07 |

Sources: windows_power_events.json (System event IDs, record IDs, timezone), interruption_timeline.json (WSL boot ID, file stat, PID and monotonic timestamps). Event 1074 shows Windows recorded a shutdown request; the record does not establish a battery cause. Windows restart and WSL boot both **preceded** the previous reset traces, so the power interruption cannot directly explain publisher loss in those traces.

The previous reset all trace has one launch, Gazebo PID 11895, with no launch_first_exited event before trace_end. World clock still had one publisher at trace end. The watchdog publisher was last recorded at monotonic 6968.006 s, reset requested at 6968.041 s, and the first topology sample showing publisher loss at 6971.046 s. The 3,0 s gap reflects the old trace's sampling/request latency; it is not the actual plugin destruction time. New traces directly capture plugin lifecycle events within the same PID and monotonic domain.

A Gazebo PID 4816 still running in the current WSL belongs to GZ_PARTITION=robot_aplus_qualification_clock_reset_cli, separate from the new isolated partitions. The test tool checks that no world-clock publisher exists before each launch. This old process was not stopped or modified.

Conclusion: the machine interruption did not invalidate the previous publisher-loss conclusion. Limitation: old traces did not capture PID start-ticks in each sample; new traces added this and confirmed one PID throughout.
