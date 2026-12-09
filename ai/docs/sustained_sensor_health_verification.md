# Sustained sensor stability and the 2 ms physics candidate

On 2026-12-08, historical FAIL results remain unchanged. The 1 ms / LiDAR 20 Hz profile has actual scan gaps in SAC full validation. No stale threshold increase, no supervisor bypass, no attribution to DDS based only on reception timestamps.

## No-motion comparison

After fixing the observer timestamp race, two separate sessions used only zero, each for more than 120 s wall while armed:

| Profile | Median RTF while armed | P05 RTF | Max ROS scan gap (ms) | Native LiDAR max gap (ms) | Result |
|---|---:|---:|---:|---:|---|
| 1 ms / 20 Hz | 0,395 | 0,105 | 291,955 | 291,722 | PASS in one session |
| 2 ms / 20 Hz | 0,866 | 0,224 | 205,487 | 218,106 | PASS in one session |

Do not treat two separate runs as a randomized performance benchmark. Collector 0 dropped; CPU usage was about 5% of one core, which may affect timing. There is no paired tracing-off control for this long fixture, so absolute overhead has not been quantified. Stats and resource logs are read-only, with no command publisher.

The candidate only changes `<physics><max_step_size>` from 0,001 → 0,002 s in a new validation world copy. A canonical XML script verifies that reverting only the timestep makes the world identical. The old world, start/goal, maps, seed and benchmark manifest remain unchanged. This configuration has not been applied to held-out scenarios. The RTF increase is measured headroom; it does not demonstrate that a specific rendering or OS scheduling mechanism has been found, and does not explain historical watchdog failures.

## Moving-stop qualification on the candidate

Zero-only strict and six synthetic pulses of 1,5 s wall all PASS, including arc 0,05/0,10 then 0,07/±0,15, straight 0,07 and spin ±0,15. Odometry reached ≥90% of the target for each required axis; Gazebo pose demonstrates motion, stopping and no reactivation. Retain stop 0,85 s, residual travel 0,04 m, rotation 0,03 rad, dwell 0,20 s simulation, watchdog 300 ms and guard heartbeat 250 ms.

Maximum observed stopping: Gazebo 0.014434 s, odometry 0.164839 s.
Do not infer completion of policy navigation or contact parity from the pulses. Policy and Nav2 pilots on the new profile still need separate verification.

## Evidence

- `ai/evidence/sustained_sensor_health_20261208/profile_comparison.json`: statistics calculated only within the armed window.
- `snapshot_fixed_1ms20hz/`, `candidate_2ms20hz/`: ROS CSV, watchdog/supervisor trace and cleanup receipts.
- `*.health.jsonl`, `*.health.summary.json`: WorldStatistics, native scan and resource/proc counters, CLOCK_MONOTONIC within the same boot; simulation time kept separate.
- `physics2ms_candidate_change.json`, `physics2ms_candidate_manifest.yaml`: canonical delta and candidate world hash.
- `ai/evidence/candidate_physics_motion_20261208/qualification_summary.json`: six stopping results, actual peak velocities, audit at the same revision.
- `regression/`: pytest, two ROS builds, current compile and diff-check.
