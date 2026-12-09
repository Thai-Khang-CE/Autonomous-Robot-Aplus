#!/bin/bash
set -eo pipefail
ulimit -c 0
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/nav2_dependency_guard_20261209/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/local/lib/python3.12/dist-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/repo/ai/scripts:/usr/lib/python3/dist-packages
timeout -s INT -k 15s 180s /home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/bin/python -c '
from pathlib import Path
from robot_aplus_rl.nav2_runtime_dependencies import verify_stage_c_nav2_runtime
import verify_stage_c_navigation_prearm as verifier
print(verify_stage_c_nav2_runtime(Path("ai/configs/stage_c/nav2_runtime_requirements.yaml")), flush=True)
verifier.OBSERVE_S=15.0
raise SystemExit(verifier.main())
' --manifest ai/configs/stage_c/scenario_manifest.runtime_v4.yaml --scenario-id open-validation-00-00 --output ai/evidence/nav2_delivery_margin_20261209/arc_stop_qualification --qualification-scan-hz 30 --benchmark-navigation --exercise-external-abort-guard --amcl-goal-assistance-enabled --qualify-motion-envelope --scheduled-stop --pulse-duration-s 1.5 --pulse-linear-mps 0.07 --pulse-angular-radps 0.15 --nav2-params ai/configs/stage_c/nav2_params.delivery_margin_candidate.yaml --nav2-composed --retain-nav2-behavior-plugins --policy-max-linear-mps 0.07 --policy-max-angular-radps 0.15
