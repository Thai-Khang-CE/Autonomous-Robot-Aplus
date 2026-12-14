#!/bin/bash
set -e
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ../bridge_diagnostic/install/local_setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/../audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
/usr/bin/python3 -m pytest -o addopts= -p no:cacheprovider -q ai/tests > ai/evidence/supervisor_candidate_recovery/regression_correct_environment.log 2>&1
