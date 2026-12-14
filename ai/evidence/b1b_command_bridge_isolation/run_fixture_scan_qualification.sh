#!/usr/bin/env bash
set -eo pipefail
umask 077
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/b1b_unblock_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
BASE=$PWD/ai/evidence/b1b_command_bridge_isolation
export PYTHONPATH="$PWD/ai/src:$PWD/../verification_artifacts/b1b_unblock_20261206/numpy_abi:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH
test -f "$(ros2 pkg prefix robot_aplus_simulation)/share/robot_aplus_simulation/config/supervisor_fastdds_loopback.xml"
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
/usr/bin/python3 "$BASE/qualify_fixture_scan.py"
