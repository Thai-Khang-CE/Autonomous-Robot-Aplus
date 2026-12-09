#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/wsl_clock_rate_recovery_20261208"
phase=arc
run_name=negative_yaw_01
case "$phase" in arc|ppo|sac) ;; *) exit 2 ;; esac
suffix=01
if [[ "$phase" == arc ]]; then suffix=02; fi
OUT="$BASE/$run_name"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
args=(/usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/configs/stage_c/scenario_manifest.generated.yaml --scenario-id open-validation-00-00 --output "$OUT" --benchmark-navigation --exercise-external-abort-guard --qualification-scan-hz 20)
test -f "$BASE/qualified_zero_outcomes.json"
/usr/bin/python3 "$BASE/verify_clock_profile_v2.py" "$run_name" > "$BASE/$run_name.clock_check.log"
/usr/bin/python3 "$BASE/audit_runtime.py" "$BASE/qualified_zero_01" --require-zero > "$BASE/$run_name.baseline_audit.log"
if [[ "$phase" == arc ]]; then
  args+=(--pulse-duration-s 0.5 --pulse-linear-mps 0.0 --pulse-angular-radps -0.04 --scheduled-stop)
elif [[ "$phase" == ppo ]]; then
  sha=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5
else
  sha=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
fi
if [[ "$phase" != arc ]]; then
args+=(--algorithm "$phase" --checkpoint "/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/$phase/extended_seed0/final_model.zip" --expected-sha256 "$sha" --pulse-duration-s 0.8 --policy-max-linear-mps 0.02 --policy-max-angular-radps 0.04)
fi
printf '%q ' "${args[@]}" > "$BASE/$run_name.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$BASE/$run_name.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$BASE/$run_name.overlay.txt"
set +e
timeout -s INT -k 12s 120s "${args[@]}" > "$BASE/$run_name.console.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$BASE/$run_name.exit_code.txt"
echo "phase=$phase exit_code=$rc evidence=$OUT"
exit "$rc"

