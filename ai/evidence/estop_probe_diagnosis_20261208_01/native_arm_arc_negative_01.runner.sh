#!/usr/bin/env bash
set -eo pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/repo/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python
set -u
RUN_DIR=/home/nvviet05/robot_aplus_ws/repo/ai/evidence/estop_probe_diagnosis_20261208_01/native_arm_arc_negative_01
LOG_PATH=/tmp/robot_aplus_native_arm_arc_negative_01_console.log
if test -e "$RUN_DIR"; then
  echo "Refusing existing evidence directory"
else
  cp "$0" "${RUN_DIR}.runner.sh"
  set +e
  timeout -s INT -k 12s 120s /usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/configs/stage_c/scenario_manifest.unique_v3.yaml --scenario-id open-validation-00-00 --output "$RUN_DIR" --benchmark-navigation --exercise-external-abort-guard --scheduled-stop --pulse-duration-s 0.5 --pulse-linear-mps 0.02 --pulse-angular-radps -0.04 > "$LOG_PATH" 2>&1
  status=$?
  if test -d "$RUN_DIR"; then
    cp "$LOG_PATH" "$RUN_DIR/console.log"
    printf '%s\n' "$status" > "$RUN_DIR/exit_code.txt"
  fi
  echo "RUN_EXIT_CODE=$status"
  echo "EVIDENCE=$RUN_DIR"
fi
