#!/bin/bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_c2_local_20261209/install/local_setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/local/lib/python3.12/dist-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/robot_aplus_simulation/lib/python3.12/site-packages:/usr/lib/python3/dist-packages
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
set -o noclobber
python3 --version > ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_environment_python.txt
/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -m pytest -o addopts= -q ai/tests --junitxml=ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_pytest.xml > ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_pytest.log 2>&1
echo 0 > ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_pytest.exit
python3 -m compileall -q ai/src/robot_aplus_rl ai/scripts ai/tests > ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_compileall.log 2>&1
echo 0 > ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_compileall.exit
git diff --check > ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_diff_check.log 2>&1
echo 0 > ai/evidence/nav2_timeout_boundary_qualification_20261209/monitor_precision_diff_check.exit
