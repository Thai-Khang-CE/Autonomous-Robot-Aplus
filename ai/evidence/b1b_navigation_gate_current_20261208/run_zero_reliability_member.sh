#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/b1b_navigation_gate_current_20261208"
run_index="${1:?run index required}"
[[ "$run_index" =~ ^(0[1-9]|10)$ ]]
phase=zero
OUT="$BASE/reliability_live_arm_token/run_$run_index"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
args=(/usr/bin/python3 ai/scripts/verify_stage_c_navigation_prearm.py --manifest ai/configs/stage_c/scenario_manifest.generated.yaml --scenario-id open-validation-00-00 --output "$OUT" --benchmark-navigation --exercise-external-abort-guard --qualification-scan-hz 20)
if [[ "$phase" == sac ]]; then
  test -f "$BASE/zero_live_arm_token_01/independent_audit.json"
  /usr/bin/python3 "$BASE/audit_validation_gate.py" "$BASE/zero_live_arm_token_01" --require-zero
  args+=(--algorithm sac --checkpoint /mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip --expected-sha256 9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54 --pulse-duration-s 0.8 --policy-max-linear-mps 0.02 --policy-max-angular-radps 0.04)
fi
printf '%q ' "${args[@]}" > "$OUT.command.txt"
ros2 pkg prefix robot_aplus_simulation > "$OUT.overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$OUT.overlay.txt"
set +e
timeout -s INT -k 12s 120s "${args[@]}" > "$OUT.console.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$OUT.exit_code.txt"
echo "phase=$phase exit_code=$rc evidence=$OUT"
if [[ "$rc" != 0 ]]; then exit "$rc"; fi
/usr/bin/python3 "$BASE/audit_validation_gate.py" "$OUT" --require-zero > "$OUT.audit.log" 2>&1
