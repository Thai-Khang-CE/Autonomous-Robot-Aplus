# B03–B05 — Command path and supervisor verification

## Command path

`ros_policy_worker` loads the policy and runs inference in a separate process. The worker only creates a TwistStamped publisher on `/cmd_vel_policy`. The header uses frame `base_link` and monotonic time on the same machine, obtained before inference. It is not a ROS sim time timestamp. An old candidate retains its original age if the worker stalls then returns late.

`ros_command_supervisor` runs in a different process with a STEADY_TIME 50 ms timer, without importing Torch or SB3. The supervisor receives candidates and independently subscribes to scan, odom, goal, clock. It checks TF without waiting at the sensor timestamp, including `base_link ← lidar_link` and `odom ← base_link`, pose in the correct child frame, goal in the same frame and extrinsics matching Xacro. Worker and supervisor share the data-reading function but have separate subscribers, TF buffers, executors and clocks. The supervisor rechecks observation, clearance and command limits; it is the only component in this integration creating a Twist publisher for `/cmd_vel`. The existing bridge receives Twist on this topic then transfers it into Gazebo.

Startup is disarmed. Service `/policy_safety/arm` checks that there is one publisher on each command path and only allows fresh candidates after the arm time. Core still requires valid feedback before forwarding. `/policy_safety/emergency_stop` returns zero immediately in the callback and latches until supervisor restart. Restart is disarmed again. The supervisor refuses remapping of the two designated topics, returns zero and disarms if it detects an additional publisher in the topology. This is a ROS graph check and does not block external publishers writing directly to the topic. Graph isolation and verification of the controller's publish authorization mechanism are needed before B1.

## Tests

| Injection | Result |
|---|---|
| Stale scan/odom, sensor stamp moving backward, clock stops advancing or resets | PASS. Zero according to freshness/epoch conditions. |
| Pose/goal frame mismatch, NaN range or nearby obstacle | PASS. Zero due to invalid observation or clearance. |
| Missing TF, lidar with XY offset, non-waiting lookup | PASS. Fake buffer throw LookupException; no usable sample. |
| NaN/Inf, out of bounds, reverse command, wrong frame or nonplanar component | PASS. Candidate discarded or zero output. |
| Blocked policy inference | PASS offline. The actual worker process is blocked in the second `predict`. The supervisor runs independently, returning zero at candidate age **0,302 s** in the final suite while the worker is still blocked. The late candidate is rejected. |
| Emergency stop | PASS. Mock publisher receives zero immediately, e-stop continues returning zero with valid candidates and refuses re-arm. |
| Routing conflict, startup not armed, timer overrun | PASS. Zero, disarm on route or timer faults. Mock confirms that worker and supervisor publish on the correct two topics, with the correct message type and steady timer. |
| Recovery after fault | PASS. Old candidates from before the fault are not reused. A fresh candidate with valid feedback can start ramping from zero. |

Default candidate, clock and sensor age is 0,3 s. Maximum scan–odom skew is 0,15 s. The supervisor independently checks 0,25 m/s, 0,7 rad/s and slew limits of 0,12 m/s², 0,6 rad/s². Zero on fault bypasses slew at the software layer. 0,302 s is the result of the watchdog test with 10 ms polling, not physical stop time or a measured scheduling/DDS bound. A controller deadman is needed to handle the supervisor or bridge stopping. There is no evidence of braking or interrupting a live robot in B0.

`pytest` runs with ROS Jazzy sourced to load real message types. Transport and TF use mocks. The worker is blocked in a separate Python process and exchanges candidates through an internal pipe. No real ROS publisher is created in the test. [Commands and log](prelive_integration_report.md)
