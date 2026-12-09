#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
export PATH=/usr/bin:/bin:/usr/local/bin
source /opt/ros/jazzy/setup.bash
source ../verification_artifacts/stage_c_nav2_composition_20261207_03/install/setup.bash
export PYTHONPATH="$PWD/ai/src:$PWD/ai/scripts:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:$PYTHONPATH"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
unset GALLIUM_DRIVER ROS_STATIC_PEERS
plans=ai/evidence/stage_c_scheduled_stop_20261207_01
python=../audit_sandbox/ai_source/.venv/bin/python
test "$#" = 1
arc=${PILOT_ARC_RADPS:?}
timeout -k 8s -s INT 150s "$python" -c 'import verify_stage_c_navigation_prearm as v; v.OBSERVE_S=15.0; v.main()' --manifest ai/evidence/stage_c_nav2_composition_20261207_01/pilot_runtime_2ms_manifest.yaml --scenario-id open-stop-qualified-pilot-runtime-2ms --nav2-params "$plans/nav2_pilot_params.yaml" --benchmark-navigation --exercise-external-abort-guard --scheduled-stop --pulse-duration-s 0.5 --pulse-linear-mps 0.02 --pulse-angular-radps "$arc" --qualification-scan-hz 30 --output "$1"
