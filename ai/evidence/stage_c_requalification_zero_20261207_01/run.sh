#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/stage_c_failure_evidence_fix_20261207_01_systempython/install/setup.bash
export PYTHONPATH="$PWD/ai/src:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
unset GALLIUM_DRIVER ROS_STATIC_PEERS
python=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python
target=$1
shift
ros2 pkg prefix robot_aplus_simulation
timeout -k 8s -s INT 120s "$python" ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/configs/stage_c/scenario_manifest.unique_v3.yaml --scenario-id open-validation-00-00 --benchmark-navigation --exercise-external-abort-guard --output "$target" "$@"
