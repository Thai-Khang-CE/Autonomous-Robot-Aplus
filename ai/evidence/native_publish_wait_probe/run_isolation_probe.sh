#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
BASE=$PWD/ai/evidence/native_publish_wait_probe
export GZ_PARTITION=robot_aplus_transport_reset_inspect ROS_DOMAIN_ID=216 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS
set -o noclobber
timeout 10s env ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT FASTRTPS_DEFAULT_PROFILES_FILE="$BASE/supervisor_loopback_udp.xml" /usr/bin/python3 "$BASE/inspect_transport_isolation.py" ros > "$BASE/ros_profile_isolation.json"
timeout 10s /usr/bin/python3 "$BASE/inspect_transport_isolation.py" gazebo > "$BASE/gazebo_isolation.json"
