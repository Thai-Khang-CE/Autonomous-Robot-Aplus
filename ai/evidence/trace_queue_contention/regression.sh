#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/shutdown_diag_20261206/install/local_setup.bash
source ../bridge_diagnostic/install/local_setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
OUT=$PWD/ai/evidence/trace_queue_contention
set +e
/usr/bin/python3 -m pytest ai/tests -ra > "$OUT/pytest.log" 2>&1
printf 'pytest_exit=%s\n' "$?" >> "$OUT/exit_codes.txt"
colcon --log-base "$OUT/build-logs" build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation > "$OUT/colcon.log" 2>&1
printf 'colcon_exit=%s\n' "$?" >> "$OUT/exit_codes.txt"
/usr/bin/python3 -m py_compile ai/src/robot_aplus_rl/command_trace.py ai/src/robot_aplus_rl/ros_command_supervisor.py ai/tests/test_command_trace_contention.py
printf 'py_compile_exit=%s\n' "$?" >> "$OUT/exit_codes.txt"
git diff --check > "$OUT/diff_check.log" 2>&1
printf 'diff_check_exit=%s\n' "$?" >> "$OUT/exit_codes.txt"
cat "$OUT/exit_codes.txt"
