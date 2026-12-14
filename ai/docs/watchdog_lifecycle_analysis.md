# Gazebo watchdog lifecycle analysis after reset

## Independent reproduction in fresh Gazebo sessions

Two new isolated fixtures used separate ROS_DOMAIN_ID and GZ_PARTITION, one Gazebo /world/aplus/clock publisher and one GZ_TO_ROS bridge for /clock. Diagnostic traces had no /cmd_vel owner. Gazebo PID/start-ticks remained unchanged throughout each trace. The C++ plugin recorded configure/reset/destroy with PID, entity and monotonic wall time.

| Reset | Gazebo PID | Old plugin | Topology after reset |
|---|---:|---|---|
| all | 14726 | configure entity 26 at 7829.65 s; reset at 7833.35 s; destroy at 7833.36 s | world clock 1; watchdog, guarded_cmd_vel, Gazebo odom all 0 publishers |
| time_only | 14460 | configure entity 26 at 7754.84 s; reset at 7758.52 s; destroy at 7758.53 s | same publisher 1/0 pattern |

Reset time_only with model lists before/after shows robot_aplus existed before reset and **was absent** afterward; walls and floor remained. The robot is dynamically created through ros_gz_sim create, so reset in this fixture removes that entity and destroys its attached system plugin. World clock continues publishing in the same PID, so publisher loss is not caused by Gazebo process death or Windows shutdown. A remaining ROS bridge /scan or /odom publisher endpoint is not proof that Gazebo sensors remain active: bridge endpoints can survive source loss.

## Reset procedure correction

simulation.launch.py has a spawn_robot option, default true to preserve the existing launch flow. The recovery fixture uses spawn_robot:=false, establishing world/clock/bridge and supervisor first. Script verify_clock_rearm.py publishes only zero TwistStamped candidates, confirms no old model/watchdog, then calls ros_gz_sim create to spawn the robot. After reset it requires the old model to disappear and old watchdog/odom publishers to be absent, then spawns a new robot. Only after the new plugin emits watchdog zero_only, fresh scan/odom/TF and a valid single clock source does it explicitly call arm. It does not clear the old plugin's latch, fabricate downstream status or change the lease or 0,85 s stop threshold.

Lifecycle log in rearm_all: same Gazebo PID 15438, entity 26 configure → reset → destroy; entity 55 configure after respawn. rearm_time has the same sequence with PID 15813. The downstream latch remains independent of supervisor/policy; no automatic arm authorization follows reset.
