#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/candidate_physics_motion_20261208"
CLOCK_BASE="$ROOT/ai/evidence/wsl_clock_rate_recovery_20261208"
mode="${1:?zero|arc05|arc07|arc07negative|straight07|spinpositive|spinnegative}"
case "$mode" in zero|arc05|arc07|arc07negative|straight07|spinpositive|spinnegative) ;; *) exit 2 ;; esac
run_name="${mode}_01"
OUT="$BASE/$run_name"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
/usr/bin/python3 "$CLOCK_BASE/verify_clock_profile_v2.py" "physics2ms_${run_name}" > "$BASE/$run_name.clock_check.log"
args=(/usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/evidence/sustained_sensor_health_20261208/physics2ms_candidate_manifest.yaml --scenario-id open-validation-00-00-physics2ms-candidate --output "$OUT" --benchmark-navigation --exercise-external-abort-guard --qualification-scan-hz 20)
args+=(--policy-max-linear-mps 0.07 --policy-max-angular-radps 0.15)
if [[ "$mode" == zero ]]; then args+=(--scheduled-stop); fi
if [[ "$mode" != zero ]]; then
 /usr/bin/python3 "$BASE/audit_envelope.py" "$BASE/zero_01" --require-zero > "$BASE/$run_name.baseline_audit.log"
 v=0.07; w=0.15
 case "$mode" in
  arc05) v=0.05; w=0.10 ;;
  arc07negative) w=-0.15 ;;
  straight07) w=0.0 ;;
  spinpositive) v=0.0 ;;
  spinnegative) v=0.0; w=-0.15 ;;
 esac
 args+=(--qualify-motion-envelope --scheduled-stop --pulse-duration-s 1.5 --pulse-linear-mps "$v" --pulse-angular-radps "$w")
fi
printf '%q ' "${args[@]}" > "$BASE/$run_name.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$BASE/$run_name.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$BASE/$run_name.overlay.txt"
set +e
timeout -s INT -k 12s 120s "${args[@]}" > "$BASE/$run_name.console.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$BASE/$run_name.exit_code.txt"
echo "mode=$mode exit_code=$rc evidence=$OUT"
exit "$rc"
