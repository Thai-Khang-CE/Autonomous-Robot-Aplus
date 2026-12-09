# B1a — ROS and Gazebo command path verification

## Test configuration

Ubuntu 24.04 WSL2, ROS 2 Jazzy, Gazebo Harmonic 8.15.0. Run headless with the default renderer on `baseline.sdf`, each case has a separate ROS domain (137–140), DDS discovery at `LOCALHOST`, no static peers, and a separate Gazebo partition. Each launch is limited to 40 seconds, probe to 65 seconds. Keep Xacro at `allow_motion=false`. No policy runs in the ROS cases. The probe sends exactly two candidate forms with zero Twist to check the feedback path: incorrect frame and a timestamp 1 second old.

## Observed ownership

| Command route | Verified publishing/receiving components |
|---|---|
| ROS `/cmd_vel_policy` | One publisher `zero_command_probe`, type TwistStamped. The supervisor subscribes. |
| ROS `/cmd_vel` | One publisher `command_safety_supervisor`, type Twist. Before supervisor startup, the graph has no publisher on this topic. |
| Gazebo `/model/robot_aplus/cmd_vel` | One publisher of type `gz.msgs.Twist` from the bridge with ROS_TO_GZ configuration. The watchdog receives here. One observer records logs. |
| Gazebo `/model/robot_aplus/guarded_cmd_vel` | One publisher of type `gz.msgs.Twist` on the simulator side, feeding DiffDrive. The bridge remains on the input topic. |

The probe uses `node.get_publishers_info_by_topic` and `gz topic -i -t`, confirming each route before each fault. Gazebo echo has messages `linear {}` and `angular {}`. All sampled ROS Twists have all six components equal to 0. This is a topology check in an isolated partition. No ACL against external publishers has been configured.

Candidates with incorrect frames or old timestamps did not create motion commands in the probe. Since both carried zero and the baseline session did not provide a valid goal, this live result has not isolated the exact rejection branch or verified NaN/Inf blocking on the wire. These cases were PASS in the rerun B0 Python tests. Baseline scans had 360 rays, 0 finite and 360 `+Inf` in all four cases. The adapter currently rejects `+Inf` by default. The no-return convention was not automatically enabled in B1a.

## Rerun

From the separate Stage B1a build workspace, source ROS and the install overlay. Keep zero-only in Xacro and use an unused domain/partition.

```bash
source /opt/ros/jazzy/setup.bash
source "$HOME/robot_aplus_ws/stage_b1_evidence/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export ROS_DOMAIN_ID=137 GZ_PARTITION=robot_aplus_b1a_probe
export PYTHONPATH="$PWD/ai/src:${PYTHONPATH:-}"
timeout -k 12s 65s python ai/scripts/verify_gazebo_command_path.py \
  --phase supervisor_loss --output /tmp/robot-aplus-b1a-probe
```

Evidence is in `~/robot_aplus_ws/stage_b1_evidence/`, including stdout for each phase, launch logs, watchdog telemetry and Gazebo command echo. [Command loss and braking results](downstream_stop_verification.md)
