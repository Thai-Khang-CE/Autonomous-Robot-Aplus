# Setup invocation failures before the single diagnostic run

These two command attempts exited before probe() created ROS or Gazebo. They are preserved separately and do not count as simulation runs.

| Evidence | Exit | Confirmed cause | ROS/Gazebo started |
|---|---:|---|---|
| Root probe.log and run_command.txt | 1 | Invocation replaced sourced PYTHONPATH; Python could not import ament_index_python. Corrected offline by appending repo and dependency paths to the sourced ROS path. | No |
| setup_guard_rejection_01/probe.log | 1 | Current guard requires GZ_PARTITION prefix robot_aplus_qualification_; first isolated name used robot_aplus_b1a_. No source guard changed. | No |

The actual run used fresh partition robot_aplus_qualification_shutdown_diag_01 and ROS domain 203. It completed once at simulation_run_01 with exit 0. No automatic retry occurred after simulation started.

The older status observer PID 1183 remained on partition robot_aplus_qualification_clock_parser_run_03 / ROS domain 233. It was preserved; the actual run used a separate partition and domain.
