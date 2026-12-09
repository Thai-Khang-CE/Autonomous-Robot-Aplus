#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/policy_navigation_physics2ms_20261208"
CLOCK_BASE="$ROOT/ai/evidence/wsl_clock_rate_recovery_20261208"
mode="${1:?zero|sac5|ppo5|sac15|ppo15|sac45|ppo45|sacfull|ppofull}"
case "$mode" in zero|sac5|ppo5|sac15|ppo15|sac45|ppo45|sacfull|ppofull) ;; *) exit 2 ;; esac
run_name="${mode}_01"
OUT="$BASE/$run_name"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
/usr/bin/python3 "$CLOCK_BASE/verify_clock_profile_v2.py" "physics2ms_policy_${run_name}" > "$BASE/$run_name.clock_check.log"
args=(/usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/evidence/sustained_sensor_health_20261208/physics2ms_candidate_manifest.yaml --scenario-id open-validation-00-00-physics2ms-candidate --output "$OUT" --benchmark-navigation --qualification-scan-hz 20 --policy-max-linear-mps 0.07 --policy-max-angular-radps 0.15)
if [[ "$mode" != zero ]]; then
 /usr/bin/python3 "$BASE/audit_navigation_phase_aware.py" "$BASE/zero_01" --require-zero > "$BASE/$run_name.baseline_audit.log"
 algorithm="${mode:0:3}"
 duration="${mode:3}"
 sha=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
 if [[ "$algorithm" == ppo ]]; then sha=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5; fi
 args+=(--algorithm "$algorithm" --checkpoint "/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/$algorithm/extended_seed0/final_model.zip" --expected-sha256 "$sha" --navigation-episode)
 if [[ "$duration" != full ]]; then args+=(--navigation-pilot-window-s "$duration"); fi
else
 args+=(--exercise-external-abort-guard)
fi
printf '%q ' "${args[@]}" > "$BASE/$run_name.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$BASE/$run_name.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$BASE/$run_name.overlay.txt"
set +e
runtime_limit=150s
if [[ "$mode" == sacfull || "$mode" == ppofull ]]; then runtime_limit=900s; fi
timeout -s INT -k 12s "$runtime_limit" "${args[@]}" > "$BASE/$run_name.console.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$BASE/$run_name.exit_code.txt"
echo "mode=$mode exit_code=$rc evidence=$OUT"
exit "$rc"
