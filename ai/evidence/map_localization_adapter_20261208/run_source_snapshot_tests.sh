#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/local_setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
test ! -e ai/evidence/map_localization_adapter_20261208/source_snapshot_tests.xml
test ! -e ai/evidence/map_localization_adapter_20261208/source_snapshot_tests.log
python3 ai/evidence/map_localization_adapter_20261208/replay_failed_localization_pose.py
set +e
python3 -m pytest ai/tests/test_localization_loss_fixture.py ai/tests/test_command_supervisor.py ai/tests/test_localization_observer_initialization.py ai/tests/test_map_localization.py ai/tests/test_ros_localized_policy_inputs.py ai/tests/test_ros_command_routes.py -o addopts= -q --junitxml=ai/evidence/map_localization_adapter_20261208/source_snapshot_tests.xml > ai/evidence/map_localization_adapter_20261208/source_snapshot_tests.log 2>&1
rc=$?
printf '%s\n' "$rc" > ai/evidence/map_localization_adapter_20261208/source_snapshot_tests.exit_code.txt
cat ai/evidence/map_localization_adapter_20261208/source_snapshot_tests.log
exit "$rc"
