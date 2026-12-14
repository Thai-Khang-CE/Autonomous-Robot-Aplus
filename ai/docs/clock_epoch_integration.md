# B57–B60: clock epoch integration without motion

## Architecture and time sources

AGENTS.md, supervisor/worker code, Gazebo watchdog, bridge, launch, reports and raw evidence B51–B56 were read before changes. Branch at the start of the round feat/gazebo-policy-adapter, HEAD ac19312596b63a0e2b01876a0278751267a72133, clean working tree. In the fixture, Gazebo /world/aplus/clock is the sim-time source; the bridge is configured GZ_TO_ROS to /clock. robot_state_publisher and the bridge enable use_sim_time; the worker/supervisor compare sensor stamps using sim-time and use monotonic wall time for watchdog, lease and candidate expiry.

The reset all and time_only traces both record exactly one Gazebo world clock publisher and one ROS /clock publisher (the ROS endpoint is ros_gz_bridge). Before launch, the inspection tool finds 0 Gazebo world clock publishers. There is no second source in these fixtures. The two-source case causing 239 backward clock steps from B51–B56 is retained unchanged, without overwriting.

## Actual reset and epoch

| Trace | Reset request wall monotonic | Observed clock/epoch | Downstream |
|---|---:|---|---|
| trace_ready with actual supervisor | 6323.403 s | Gazebo clock returns to 0 at 6323.940 s; supervisor records epoch 0 → 2 at 6323.943 s | initial arm PASS at 6323.401 s, arm immediately after reset rejected at 6323.951 s |
| reset_all_inspection | 6968.041 s | Gazebo 1.002 → 0.0 s, epoch 0 → 1; ROS subscriber has no observed backward step | watchdog publisher 1 → 0, stays 0 across 34 topology samples after reset |
| reset_time_inspection | 7025.530 s | Gazebo 2.049 → 0.0 s, epoch 0 → 1 | watchdog publisher 1 → 0, stays 0 across 41 topology samples after reset |

Events have separate monotonic receipt time, sim-time and epoch; timestamps from the two clock domains are not subtracted. The Python reset command sometimes returned a 3 s timeout but the raw Gazebo world clock confirmed that reset occurred afterward. ACK timeout is not used as an indication of the reset result.

RosPolicyInputs opens a new epoch when Gazebo clock moves backward even if ROS /clock does not show a backward step; the code clears scan, odometry, goal and TF buffer. B51–B56 unit tests confirm clearing and the requirement for fresh data. This round has not verified each of those caches through introspection in the actual ROS supervisor process; the supervisor log confirms sim=None and has_inputs=False after reset. Candidates are cleared when the supervisor sees an epoch change; there are no candidates other than 0 in the fixtures. DDS has not demonstrated that a stale candidate can arrive after valid re-arming, because the re-armed state cannot be reached.

Raw evidence: ../evidence/clock_epoch_integration/. The tests do not run the robot.
