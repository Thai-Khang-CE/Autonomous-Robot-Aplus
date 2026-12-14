set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
E=$PWD/ai/evidence/prearm_qualification
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -ra > "$E/pytest_final.log" 2>&1
echo 'pytest 0' > "$E/regression_final.exit"
colcon --log-base "$E/build-logs" build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation > "$E/colcon_final.log" 2>&1
echo 'colcon 0' >> "$E/regression_final.exit"
python3 -m py_compile ai/src/robot_aplus_rl/{ros_command_supervisor,command_trace}.py ai/scripts/verify_policy_navigation.py
git diff --check
echo 'py_compile 0, diff --check 0' >> "$E/regression_final.exit"
