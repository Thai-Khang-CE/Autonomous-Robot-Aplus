#!/bin/bash
set -eo pipefail
ulimit -c 0
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/nav2_dependency_guard_20261209/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/local/lib/python3.12/dist-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/repo/ai/scripts:/usr/lib/python3/dist-packages
set -o noclobber
timeout -s INT -k 15s 110s /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python ai/evidence/terminal_command_drain_20261209/disarmed_sensor_supervisor_step2ms_resource_probe.py ai/evidence/terminal_command_drain_20261209/disarmed_supervisor_physics2ms_01 > ai/evidence/terminal_command_drain_20261209/disarmed_supervisor_physics2ms_01.launcher.log 2>&1
