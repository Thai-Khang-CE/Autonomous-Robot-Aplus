#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
python3 /home/nvviet05/robot_aplus_ws/repo/ai/evidence/policy_navigation_physics2ms_20261208/snapshot_current_native_status.py
