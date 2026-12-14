#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/local_setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 -m py_compile ai/scripts/verify_stage_c_navigation_prearm.py ai/src/robot_aplus_rl/ros_command_supervisor.py ai/src/robot_aplus_rl/command_supervisor.py ai/src/robot_aplus_rl/ros_policy_inputs.py ai/src/robot_aplus_rl/ros_policy_worker.py
python3 -m pytest ai/tests/test_worker_localization_readiness.py ai/tests/test_localization_loss_fixture.py ai/tests/test_ros_localized_policy_inputs.py ai/tests/test_command_supervisor.py -o addopts= -q --junitxml=ai/evidence/amcl_assisted_navigation_20261208/ppo_owner_fix_tests.xml > ai/evidence/amcl_assisted_navigation_20261208/ppo_owner_fix_tests.log 2>&1
rc=$?
printf '%s\n' "$rc" > ai/evidence/amcl_assisted_navigation_20261208/ppo_owner_fix_tests.exit_code.txt
cat ai/evidence/amcl_assisted_navigation_20261208/ppo_owner_fix_tests.log
exit "$rc"
