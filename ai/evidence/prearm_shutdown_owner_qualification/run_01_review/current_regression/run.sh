set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
E=$PWD/ai/evidence/prearm_shutdown_owner_qualification/run_01_review/current_regression
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -ra > "$E/pytest.log" 2>&1
echo 'pytest 0' > "$E/regression.exit"
colcon --log-base "$E/build-logs" build --base-paths src --packages-select robot_aplus_description robot_aplus_simulation > "$E/colcon.log" 2>&1
echo 'colcon 0' >> "$E/regression.exit"
python3 -m py_compile ai/src/robot_aplus_rl/{ros_command_supervisor,command_trace,command_owner_identity,command_supervisor,ros_policy_inputs}.py ai/scripts/{verify_policy_navigation,verify_gazebo_command_path,record_gazebo_clock}.py ai/tests/{test_evidence_finalization,test_command_owner_identity,test_ros_command_routes}.py
python3 -m py_compile ai/evidence/shutdown_runtime_diagnosis/*.py ai/evidence/rsp_signal_diagnosis/*.py
python3 -m py_compile ai/tests/test_supervisor_shutdown.py
git diff --check
echo 'py_compile 0, diff --check 0' >> "$E/regression.exit"
