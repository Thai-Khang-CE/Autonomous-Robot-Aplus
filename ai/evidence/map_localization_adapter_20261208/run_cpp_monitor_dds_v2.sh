#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/local_setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
BASE="$PWD/ai/evidence/map_localization_adapter_20261208"
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export ROBOT_APLUS_TRACE_PATH="$BASE/cpp_monitor_dds_trace.v2.jsonl"
test ! -e "$BASE/cpp_monitor_dds_verification.v2.json"
set +e
timeout -s INT -k 5s 15s python3 "$BASE/verify_cpp_monitor_dds_v2.py" > "$BASE/cpp_monitor_dds.v2.log" 2>&1
rc=$?
printf '%s\n' "$rc" > "$BASE/cpp_monitor_dds.v2.exit_code.txt"
cat "$BASE/cpp_monitor_dds.v2.log"
exit "$rc"
