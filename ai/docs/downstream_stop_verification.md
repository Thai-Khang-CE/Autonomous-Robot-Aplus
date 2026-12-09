# B1a — Stop verification at the Gazebo layer

## DiffDrive and implementation mechanism

The source code at the exact tag `gz-sim8_8.15.0` was inspected. The `OnCmdVel` callback retains `targetVel`. `UpdateVelocity` continues to use the stored target and applies a limiter on each update. No command age check was found in that processing path. The disable callback can clear the target upon receiving a message, so it still needs a command-loss detection mechanism itself. [DiffDrive 8.15.0 source code](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/diff_drive/DiffDrive.cc)

A Gazebo system `CommandWatchdog` running in the simulator process was added. It receives Twist on the public bridge topic, forwards it to the private DiffDrive topic and maintains a **300 ms** lease using a steady clock. Expiry, pause after receiving a command, a stalled sim update, reset, an invalid command or emergency stop causes a latch. There is no re-arm service. It writes zero directly to both `JointVelocityCmd` components at PreUpdate with priority 10, after DiffDrive priority 0, and also sends zero Twist to DiffDrive to clear its stored target. The Transport E-stop uses `/model/robot_aplus/command_watchdog/estop` and does not depend on the ROS bridge. Xacro locks `allow_motion=false` for B1a.

## Actual zero-only evidence

| Fault | Watchdog and wheel targets | Gazebo pose before/after | Odom |
|---|---|---:|---|
| SIGKILL supervisor | `expired`, both targets zero | ΔXY 0,000000 m | ΔXY < 10⁻¹⁸ m |
| SIGKILL bridge | `expired`, both targets zero | ΔXY 0,000000 m | No new odom after bridge loss |
| Pause then resume | `paused` latched, target zero; odom continues after resume | ΔXY 0,000000 m | ΔXY < 10⁻¹⁸ m |
| ROS emergency stop and Gazebo Transport e-stop | Both services respond, watchdog latched `emergency_stop`, target zero | ΔXY 0,000000 m | ΔXY < 10⁻¹⁸ m |

Pose was read independently with `gz model -m robot_aplus --pose`, with a printed resolution of 10⁻⁶ m. Each probe checks the components in the simulator and reads pose/odom. These runs keep the robot at rest. The total measurement time includes CLI calls and odom reception, and is not braking latency.

The initial bridge loss case had a watchdog latch of `simulator_stalled` during renderer startup, before fault injection. After the probe waited for stable scan/odom before sending zero, the separate bridge loss case returned PASS with `expired`. The initial failure is saved in `bridge_loss_initial.log`.

## Mandatory gate

**NOT PASSED.** B1a demonstrated that supervisor/bridge loss leads to a zero setpoint even when ROS disconnects. All cases started with a zero target, so stopping from a moving setpoint, deceleration or stopping distance has not been demonstrated. Dynamics checks, mapping signs when the wheels move, velocity and acceleration limits at nonzero output are all **NOT RUN**. The values 0,25 m/s, 0,7 rad/s, 0,12 m/s² and 0,6 rad/s² are in Xacro and have been cross-checked in unit tests, but have not been measured on a Gazebo trajectory.

Keep the zero-only lock. Verifying the guard from a nonzero state requires an isolated fixture that can check setpoint overwrite without allowing robot motion, along with a check with quantitative braking criteria before using a closed-loop policy. Transport publishing authority still relies on isolation and observed topology.
