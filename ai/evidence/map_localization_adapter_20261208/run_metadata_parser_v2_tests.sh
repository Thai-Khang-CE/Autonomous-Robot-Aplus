#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
test ! -e ai/evidence/map_localization_adapter_20261208/metadata_parser_v2_tests.xml
test ! -e ai/evidence/map_localization_adapter_20261208/metadata_parser_v2_tests.log
set +e
python3 -m pytest ai/tests/test_localization_observer_initialization.py ai/tests/test_map_localization.py ai/tests/test_ros_localized_policy_inputs.py ai/tests/test_ros_command_routes.py -o addopts= -q --junitxml=ai/evidence/map_localization_adapter_20261208/metadata_parser_v2_tests.xml > ai/evidence/map_localization_adapter_20261208/metadata_parser_v2_tests.log 2>&1
rc=$?
printf '%s\n' "$rc" > ai/evidence/map_localization_adapter_20261208/metadata_parser_v2_tests.exit_code.txt
cat ai/evidence/map_localization_adapter_20261208/metadata_parser_v2_tests.log
exit "$rc"

python3 ai/evidence/map_localization_adapter_20261208/verify_actual_metadata.py > ai/evidence/map_localization_adapter_20261208/actual_ros_dds_metadata.log 2>&1
