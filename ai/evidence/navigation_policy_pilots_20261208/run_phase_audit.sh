#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
BASE="$PWD/ai/evidence/navigation_policy_pilots_20261208"
python3 "$BASE/audit_navigation_phase_aware.py" "$BASE/zero_02" --require-zero > "$BASE/zero_02.phase_audit.log" 2>&1
python3 "$BASE/audit_navigation_phase_aware.py" "$BASE/ppo5_02" > "$BASE/ppo5_02.phase_audit.log" 2>&1
