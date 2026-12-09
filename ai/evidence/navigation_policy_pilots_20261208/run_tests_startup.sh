#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
cd /home/nvviet05/robot_aplus_ws/repo
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 -m pytest ai/tests/test_disarmed_startup_readiness.py ai/tests/test_stage_c_readiness.py ai/tests/test_navigation_pilot_window.py ai/tests/test_motion_envelope_qualification.py ai/tests/test_controlled_policy_pilot.py ai/tests/test_bounded_motion.py -q --junitxml=ai/evidence/navigation_policy_pilots_20261208/pytest_startup.xml > ai/evidence/navigation_policy_pilots_20261208/pytest_startup.log 2>&1
cat ai/evidence/navigation_policy_pilots_20261208/pytest_startup.log
python3 -m py_compile ai/scripts/verify_stage_c_navigation_prearm.py
