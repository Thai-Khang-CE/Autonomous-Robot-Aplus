#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
set +e
timeout 180 python3 ai/evidence/stage_c_runtime_freeze_20261208/freeze_v2.py > ai/evidence/stage_c_runtime_freeze_20261208/freeze.v2.log 2>&1
rc=$?
printf '%s\n' "$rc" > ai/evidence/stage_c_runtime_freeze_20261208/freeze.v2.exit_code.txt
cat ai/evidence/stage_c_runtime_freeze_20261208/freeze.v2.log
exit "$rc"
