# B31–B32: qualification of negative yaw and combined motion

**Gate 1: PASS in the isolated Gazebo fixture.** Source: [raw evidence](../evidence/controlled_navigation/), copied byte for byte from the separate run directory; hashes in \`SHA256SUMS\`. No hardware was connected. The preflight established one ROS publisher on \`/cmd_vel\` (the supervisor), one Gazebo Transport publisher on \`/model/robot_aplus/cmd_vel\` (the downstream watchdog), a working independent emergency stop, a bounded fixture and finite 360-beam LaserScan.

Commands were bounded to \`(v=0, ω=-0.05 rad/s)\` and \`(v=0.02 m/s, ω=+0.04 rad/s)\`, with an independent four-second abort process and simulator qualification lease of two seconds, radius 0.09 m, absolute yaw 0.12 rad and command expiry 0.3 s. Acceptance was measured from fault injection to sustained stop using **both** Gazebo pose and odometry: at most 0.85 s wall time, 0.04 m residual translation and 0.03 rad residual rotation; velocities at most 0.003 m/s and 0.005 rad/s for 0.2 s simulation time. These are the original B1a+ limits.

| Pattern | Injected fault | Gazebo/odom stop wall (s) | Residual translation (m), max stream | Residual rotation (rad), max stream | Result |
|---|---|---:|---:|---:|---|
| Negative yaw | Candidate timeout | 0.310/0.344 | ~0 | 0.009827 | PASS |
| Negative yaw | Supervisor termination | 0.268/0.281 | ~0 | 0.014928 | PASS |
| Negative yaw | Bridge termination | 0.301/0.308 | ~0 | 0.015842 | PASS |
| Negative yaw | Emergency stop | 0.013/0.020 | ~0 | 0.000483 | PASS |
| Linear plus yaw | Candidate timeout | 0.296/0.299 | 0.005240 | 0.010892 | PASS |
| Linear plus yaw | Supervisor termination | 0.269/0.271 | 0.005404 | 0.011623 | PASS |
| Linear plus yaw | Bridge termination | 0.318/0.313 | 0.006284 | 0.013512 | PASS |
| Linear plus yaw | Emergency stop | 0.022/0.020 | 0.000424 | 0.000927 | PASS |

Odom measured −0.05 rad/s for negative yaw and +0.02 m/s, +0.04 rad/s for the arc. Gazebo pose derivatives corroborated motion and the final zero state. The status log shows watchdog expiry or emergency-stop latching after upstream failures. The eight separate logs, pose/odometry CSV files, supervisor commands and watchdog status are preserved under the matching names in the evidence directory. The tests only qualify these two low-speed patterns in this fixture; other speeds and contacts are NOT RUN.
