#!/usr/bin/env bash
set -o pipefail
cd /home/nvviet05/robot_aplus_ws/repo
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH=/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:/home/nvviet05/robot_aplus_ws/repo/ai/src:/home/nvviet05/robot_aplus_ws/repo/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python
RUN=ai/evidence/estop_probe_diagnosis_20261208_01/native_arm_ppo_bounded_08s_02
if test -e "$RUN"; then
  echo "refusing to overwrite existing run folder: $RUN" >&2
  exit 2
fi
timeout --signal=TERM --kill-after=5s 120s /usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py \
  --manifest ai/configs/stage_c/scenario_manifest.generated.yaml \
  --scenario-id open-validation-00-00 \
  --output "$RUN" \
  --pulse-duration-s 0.8 \
  --algorithm ppo \
  --checkpoint /mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/ppo/extended_seed0/final_model.zip \
  --expected-sha256 0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5 \
  --policy-max-linear-mps 0.02 \
  --policy-max-angular-radps 0.04 \
  --benchmark-navigation \
  --exercise-external-abort-guard \
  > "$RUN.console.log" 2>&1
status=$?
printf '%s\n' "$status" > "$RUN.exit_code.txt"
printf 'bounded_ppo_exit=%s\noutput=%s\n' "$status" "$RUN"
exit "$status"
