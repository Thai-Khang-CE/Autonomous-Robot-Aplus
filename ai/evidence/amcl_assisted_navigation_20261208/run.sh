#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/amcl_assisted_navigation_20261208"
mode="${1:?moving_stop|sac08|ppo08|sac5|ppo5|sac45|ppo45}"
case "$mode" in moving_stop|sac08|ppo08|sac5|ppo5|sac45|ppo45) ;; *) exit 2 ;; esac
run_name="${mode}_02"
OUT="$BASE/$run_name"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/verification_artifacts/stage_c_nav2_lifecycle_fix_20261207_01/install/local_setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/local_setup.bash
export PYTHONPATH="$ROOT/ai/src:$ROOT/ai/scripts:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$PYTHONPATH"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
python3 ai/evidence/wsl_clock_rate_recovery_20261208/verify_clock_profile_v2.py "amcl_navigation_v2_${run_name}" > "$BASE/$run_name.clock_check.log"
python3 "$BASE/audit_assisted_motion.py" ai/evidence/map_localization_adapter_20261208/localized_loss_03 --require-zero > "$BASE/$run_name.baseline_audit.log"
args=(python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/evidence/sustained_sensor_health_20261208/physics2ms_candidate_manifest.yaml --scenario-id open-validation-00-00-physics2ms-candidate --output "$OUT" --benchmark-navigation --qualification-scan-hz 20 --amcl-goal-assistance-enabled --nav2-composed --nav2-params ai/configs/stage_c/nav2_params.amcl_candidate.yaml)
if [[ "$mode" == moving_stop ]]; then
 args+=(--policy-max-linear-mps 0.02 --policy-max-angular-radps 0.04 --exercise-external-abort-guard --pulse-duration-s 0.5 --pulse-linear-mps 0.02 --pulse-angular-radps 0.04 --scheduled-stop)
else
 algorithm="${mode:0:3}"
 duration="${mode:3}"
 sha=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
 if [[ "$algorithm" == ppo ]]; then sha=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5; fi
 args+=(--algorithm "$algorithm" --checkpoint "/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/$algorithm/extended_seed0/final_model.zip" --expected-sha256 "$sha")
 if [[ "$duration" == 08 ]]; then
  args+=(--policy-max-linear-mps 0.02 --policy-max-angular-radps 0.04 --exercise-external-abort-guard --pulse-duration-s 0.8)
 else
  args+=(--policy-max-linear-mps 0.07 --policy-max-angular-radps 0.15 --navigation-episode --navigation-pilot-window-s "$duration")
 fi
fi
printf '%q ' "${args[@]}" > "$BASE/$run_name.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$BASE/$run_name.overlay.txt"
ros2 pkg prefix nav2_lifecycle_manager >> "$BASE/$run_name.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$BASE/$run_name.overlay.txt"
set +e
timeout -s INT -k 12s 150s "${args[@]}" > "$BASE/$run_name.console.log" 2>&1
rc=$?
printf '%s\n' "$rc" > "$BASE/$run_name.exit_code.txt"
echo "mode=$mode exit_code=$rc evidence=$OUT"
exit "$rc"
