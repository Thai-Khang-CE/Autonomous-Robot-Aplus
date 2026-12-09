#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
colcon --log-base ai/evidence/sustained_sensor_health_20261208/candidate_colcon_log build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/build --install-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install --executor sequential > ai/evidence/sustained_sensor_health_20261208/candidate_build.log 2>&1
