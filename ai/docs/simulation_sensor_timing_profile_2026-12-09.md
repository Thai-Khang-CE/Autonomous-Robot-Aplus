# Sensor timing profile — 2026-12-09

## Purpose and scope

Motion was not reopened after zero_native_timeout_01 failed with scan_stale. Scan source stamps 19.300→19.334 s differ by 34 ms sim, but the ROS/Gazebo observers were separated by 352.670/373.260 ms wall. During the same window, the clock continued advancing and its maximum gap was 40.719 ms. The specific source of delay—rendering, sensor update, scheduling or transport—was not identified. A power query after the FAIL is not evidence of its cause. The original FAIL and 1259 zero publish calls are preserved.

Three separate disarmed measurements used the same generated-world geometry, 30 Hz scan, headless ogre2 and separate bridges. There was no navigation goal, policy/candidate publisher or arm operation. In the two supervisor profiles, goal data was provided to construct inputs and the zero-only interlock was enabled; cutoff/arm was not confirmed. The resource collector reuses `ai/evidence/sustained_sensor_health_20261208/collect_health.py`. These are diagnostics, not safety qualification or benchmark results.

| Profile | Wall measurement window | Maximum ROS/GZ scan gap | Median native-reported RTF | Actual final publish calls |
|---|---:|---:|---:|---:|
| Robot/bridges, 1 ms, no supervisor | 44.678 s | 151.724/156.364 ms | 0.4324 | 0 |
| Add disarmed supervisor, 1 ms | 44.626 s | 145.634/143.674 ms | 0.5007 | 902, all zero |
| Disarmed supervisor, 2 ms candidate | 44.595 s | 79.289/80.519 ms | 0.9986 | 938, all zero |

Native-statistics RTF is the system's reported value for each sample. Its instantaneous minimum/maximum is not a worst-case guarantee. Runs were not randomized and n=1 per profile; the medians do not establish causality. Neither supervisor trace contains arm_transition or authorized_decision.

## The 2 ms candidate

Reuse the existing, installed SDF:
`src/robot_aplus_simulation/worlds/stage_c_generated_unique_v3/open_validation_00_physics2ms_candidate.sdf`,
SHA256 `7e39d451ece6400192ac73caaec6256acf27e2af5a9c2bd7651c8aa77259785e`.
After removing the physics element, the XML is identical to the original. Only max_step_size changes from 0.001→0.002; target RTF remains 1. The XML physics-profile name is still 1ms, so that log label is not evidence of step size.

The 45 s evidence supports testing a performance candidate with greater sensor margin. It does not prove that the historical root cause is fixed or guarantee full-stack operation. Before motion, require full-stack zero 120 sim with the actual guard, followed by moving-stop tests on the 2 ms dynamics. The watchdog remains 300 ms, stop acceptance 0.85 s, sensor freshness 300 ms; goals, dimensions and checkpoints are unchanged. Adoption as nominal requires a new freeze applied to every method; do not mix configurations in a benchmark.

## Data and overhead limits

Raw data is under `ai/evidence/terminal_command_drain_20261209/`:
`disarmed_resource_01/`, `disarmed_supervisor_resource_01/`, `disarmed_supervisor_physics2ms_01/`.
Each directory has summary, analysis, native_health.jsonl, events.jsonl, cleanup and sibling scripts reproducing the command.
The native collector dropped 0 records; CPU use was approximately 2.06–2.14 s over 52–55 s raw wall time, about 4% of one core. There is no randomized tracing-off/on comparison for the observer and logging overhead; this is not a precise overhead measurement for all tracing.

Median Gazebo CPU was about 209–221% of one core and supervisor CPU about 106–114%; multithreaded processes can exceed 100%. These values do not establish thread blocking or core saturation. /proc pressure, memory and schedstat are retained in raw data. WSL timestamps share CLOCK_MONOTONIC and boot ID; the native collector also records RAW to check interval rates. Do not subtract Windows QPC from WSL MONOTONIC. Windows host snapshots provide UTC/QPC context only; determine overlap from timestamps and do not infer microsecond causality.

Decision at this record: the diagnostics captured data successfully, but the full-stack scan-gap root cause remains unresolved. A full-stack zero 120 sim qualification of the 2 ms candidate is being checked separately. Historical 304.510 ms / 318.592 ms / rclpy causes remain UNRESOLVED.
