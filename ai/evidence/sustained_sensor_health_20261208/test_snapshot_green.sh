#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
set +e
python3 -m pytest ai/tests/test_observer_freshness_snapshot.py -o addopts= -q > ai/evidence/sustained_sensor_health_20261208/snapshot_green.log 2>&1
rc=$?
printf '%s\n' "$rc" > ai/evidence/sustained_sensor_health_20261208/snapshot_green.exit_code.txt
cat ai/evidence/sustained_sensor_health_20261208/snapshot_green.log
exit "$rc"
