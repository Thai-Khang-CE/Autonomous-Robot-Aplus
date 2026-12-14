#!/bin/bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/functional_naming_verification_20261209/install/local_setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/local/lib/python3.12/dist-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/robot_aplus_simulation/lib/python3.12/site-packages:/usr/lib/python3/dist-packages
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
set -o noclobber
/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python ai/evidence/functional_naming_migration_20261209/verify_runtime_aliases.py > ai/evidence/functional_naming_migration_20261209/runtime_alias_verification.log 2>&1
