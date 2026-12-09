# B81–B86: RuntimeError analysis when rclpy reads a subscription

## Preservation and environment

Branch `feat/gazebo-policy-adapter`, HEAD at session start `8d421dd0944b6ee0d47b216ff4b2f2617ccaa158`; all uncommitted changes and B75 evidence were preserved. Pre-edit copies are outside the repo at `/home/nvviet05/robot_aplus_ws/subscription_recovery_evidence/preexisting_tracked.patch` (SHA-256 `808ad3c4d71019498a8a349c5e77a26db31928b9f61104f49358640162ab79aa`) and `preexisting_untracked.tar` (SHA-256 `e34258f36fbc2e855249e94f018d3e753bb2553e668cd516daa30fb26a548923`).

Ubuntu 24.04.5 WSL2, ROS 2 Jazzy, Python 3.12.3, `rmw_fastrtps_cpp`. The supervisor calls `rclpy.spin(node)`, using the default `SingleThreadedExecutor` and a context from `rclpy.init()`; `TransformListener(..., spin_thread=False)`. The same process also has a Gazebo clock callback through `gz.transport13` and a thread that only reads the topology monitor's stdout. No second ROS executor or subscription destruction during spin was found. Runs used separate ROS_DOMAIN_ID/GZ_PARTITION; an old Gazebo PID 4816 existed in another partition, with no overlapping endpoints in the verification sessions.

## Original traceback and identification limits

B75 `policy_preflight_updated/supervisor.log` records RuntimeError in `rclpy.executors._take_subscription` → `sub.handle.take_message(sub.msg_type, sub.raw)`: `Unable to convert call argument '0' to Python object`. The original log does not contain `sub.topic_name`, so **the specific subscription cannot be confirmed**. The supervisor then exited before arm; watchdog `expired` after 300,678 ms and wheel targets remained zero.

The `diagnostic_sitecustomize.py` probe records all created subscriptions and records the topic if `_take_subscription` throws RuntimeError, then rethrows it unchanged. Five zero-only reproduction attempts with the probe **did not reproduce the same RuntimeError**: they stopped at the Gazebo e-stop readiness check; sessions 4/5 recorded `transport_ok=false`. `diagnostic_reproduction_4` recorded supervisor exit `-11` (SIGSEGV) and the faulthandler stack was insufficient to attribute it to a subscription; `diagnostic_reproduction_5` recorded 499.800 bytes of before/after take trace, but no failed take. Installed ROS was not modified, and RuntimeError was not caught and ignored. Neither SIGSEGV nor the e-stop error is attributed to a topic without evidence.

Candidate supervisor subscriptions (from source and subscription-creation trace):

| Topic | Message | QoS / callback | Node/executor |
|---|---|---|---|
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | `TransformListener` profile; TF callback | `command_safety_supervisor`, SingleThreadedExecutor |
| `/scan` | `sensor_msgs/LaserScan` | sensor data: best effort, volatile, depth 5; `_on_scan` | same node/executor |
| `/odom` | `nav_msgs/Odometry` | sensor data; `_on_odom` | same node/executor |
| `/clock` | `rosgraph_msgs/Clock` | sensor data; `_on_clock` | same node/executor |
| `/model/robot_aplus/command_watchdog/status` | `std_msgs/String` | reliable, volatile, depth 10; `_on_downstream_status` and `_on_downstream` (two subscriptions) | same node/executor |
| `/goal_pose` | `geometry_msgs/PoseStamped` | reliable, volatile, depth 1; `_on_goal` | same node/executor |
| `/cmd_vel_policy` | `geometry_msgs/TwistStamped` | reliable, volatile, depth 1; `_on_candidate` | same node/executor |
| `/policy_safety/stop_request` | `std_msgs/String` | reliable, volatile, depth 10; `_on_stop_request` | same node/executor |

There is no evidence of a bridge restart in the original failure session or the nominal series. rclpy shutdown due to SIGINT in some diagnostic traces creates `RCLError: publisher's context is invalid` in the cleanup path; it occurs **after** preflight FAIL and cannot explain the RuntimeError before arm. This is not inferred to be the same error.

## Separately isolated harness error

The B75 harness added a Gazebo `/world/aplus/clock` callback in the same Python process/GazeboNode that uses the synchronous e-stop service. All five diagnostic sessions of that type stopped at the service check; `abort_probe.json` recorded `transport_ok=false` (sessions 4/5). This is a strong correlation with the dense 1 kHz callback stream, not stack-level proof. Minimal harness fix: `record_gazebo_clock.py` records the clock in a separate read-only process; the harness still checks for one Gazebo/ROS publisher, clock freshness, and epoch, and the supervisor still uses its direct clock check. After process separation, the service responded in the preview and subsequent preflights. No changes to supervisor logic, watchdog, middleware, or the thresholds of 300 ms or 0,85 s.

**Unresolved risk:** one preflight in each series of 10 still had watchdog `expired` before stop (300,986 ms and 304,510 ms). In the first session, the supervisor log had tick gaps of 333–369 ms; the second strict verification session had no gap log >150 ms, so ROS publication loss, bridge delay, and the Gazebo receive path cannot yet be distinguished. The watchdog failed closed and pose remained zero. There is not yet sufficient independent ROS publication trace and downstream receipt trace for each zero to locate the failing segment. No claim is made that the original RuntimeError has been fixed at its root cause.
