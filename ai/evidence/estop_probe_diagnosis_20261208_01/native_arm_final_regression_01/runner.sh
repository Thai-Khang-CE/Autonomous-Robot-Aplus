#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/repo/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python
RUN_DIR=/home/nvviet05/robot_aplus_ws/repo/ai/evidence/estop_probe_diagnosis_20261208_01/native_arm_final_regression_01
mkdir -p "$RUN_DIR"
cp "$0" "$RUN_DIR/runner.sh"
printf '%s\n' "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -o addopts= -q -rA --junitxml=$RUN_DIR/pytest.xml" "colcon --log-base $RUN_DIR/colcon_log build --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/build --install-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install" "/usr/bin/python3 -m py_compile ai/scripts/verify_stage_c_navigation_prearm.py ai/src/robot_aplus_rl/command_supervisor.py ai/src/robot_aplus_rl/ros_command_supervisor.py ai/src/robot_aplus_rl/ros_policy_worker.py ai/src/robot_aplus_rl/ros_policy_inputs.py" "git diff --check" > "$RUN_DIR/commands.txt"
set +e
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest ai/tests -o addopts= -q -rA --junitxml="$RUN_DIR/pytest.xml" > "$RUN_DIR/pytest.log" 2>&1
pytest_status=$?
printf '%s\n' "$pytest_status" > "$RUN_DIR/pytest_exit_code.txt"
colcon --log-base "$RUN_DIR/colcon_log" build --packages-select robot_aplus_description robot_aplus_simulation --build-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/build --install-base /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install > "$RUN_DIR/colcon.log" 2>&1
colcon_status=$?
printf '%s\n' "$colcon_status" > "$RUN_DIR/colcon_exit_code.txt"
/usr/bin/python3 -m py_compile ai/scripts/verify_stage_c_navigation_prearm.py ai/src/robot_aplus_rl/command_supervisor.py ai/src/robot_aplus_rl/ros_command_supervisor.py ai/src/robot_aplus_rl/ros_policy_worker.py ai/src/robot_aplus_rl/ros_policy_inputs.py > "$RUN_DIR/py_compile.log" 2>&1
pycompile_status=$?
printf '%s\n' "$pycompile_status" > "$RUN_DIR/py_compile_exit_code.txt"
git diff --check > "$RUN_DIR/diff_check.log" 2>&1
diff_status=$?
printf '%s\n' "$diff_status" > "$RUN_DIR/diff_check_exit_code.txt"
git status --short --branch > "$RUN_DIR/git_status.txt"
git diff --stat > "$RUN_DIR/git_diff_stat.txt"
echo "pytest_exit=$pytest_status colcon_exit=$colcon_status py_compile_exit=$pycompile_status diff_check_exit=$diff_status"
