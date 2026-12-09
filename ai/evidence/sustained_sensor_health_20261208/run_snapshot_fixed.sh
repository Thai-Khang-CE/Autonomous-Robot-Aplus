#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
set +e
timeout -s INT -k 12s 200s python3 ai/evidence/sustained_sensor_health_20261208/run_health.py snapshot_fixed_1ms20hz > ai/evidence/sustained_sensor_health_20261208/snapshot_fixed_1ms20hz.console.log 2>&1
rc=$?
printf '%s\n' "$rc" > ai/evidence/sustained_sensor_health_20261208/snapshot_fixed_1ms20hz.exit_code.txt
exit "$rc"
