#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/b1b_fault_closure_current_20261208"
stage="${1:?usage: run_current_fault_qualification_domain_safe.sh preflight_03|timeout_02|sensor_loss_02}"
case "$stage" in preflight_03|timeout_02|sensor_loss_02) ;; *) exit 2 ;; esac
if [[ "$stage" == preflight_03 ]]; then
  phase=preflight
  domain=216
  OUT="$BASE/preflight_03"
elif [[ "$stage" == timeout_02 ]]; then
  test -f "$BASE/preflight_03/strict_pass_current_validator.json"
  phase=timeout
  domain=217
  algorithm=sac
  checkpoint=/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/sac/extended_seed0/final_model.zip
  expected=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
  OUT="$BASE/timeout_02"
else
  test -f "$BASE/preflight_03/strict_pass_current_validator.json"
  test -f "$BASE/timeout_02/strict_pass_current.json"
  phase=sensor_loss
  domain=218
  algorithm=ppo
  checkpoint=/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/ppo/extended_seed0/final_model.zip
  expected=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5
  OUT="$BASE/sensor_loss_02"
fi
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/setup.bash
test "$(ros2 pkg prefix robot_aplus_simulation)" = /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/robot_aplus_simulation
test "$(ros2 pkg prefix ros_gz_bridge)" = /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/ros_gz_bridge
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID="$domain"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY
export GZ_PARTITION="robot_aplus_qualification_b1b_current_fault_closure_$stage"
mkdir -p "$OUT"
export BRIDGE_TRACE_DIR="$OUT"
export ROBOT_APLUS_TRACE_MODE=expanded
if [[ "$phase" == preflight ]]; then
  args=(--phase preflight --verify-zero-arm --zero-arm-observation-seconds 1.0)
else
  args=(--phase "$phase" --algorithm "$algorithm" --checkpoint "$checkpoint" --expected-sha256 "$expected" --preflight "$BASE/preflight_03/approved_policy_fixture.json")
fi
printf '%q ' /usr/bin/python3 ai/scripts/verify_policy_navigation.py "${args[@]}" --output "$OUT" > "$OUT/run_command.txt"
printf '\n' >> "$OUT/run_command.txt"
set +e
timeout -k 6s -s INT 85s /usr/bin/python3 ai/scripts/verify_policy_navigation.py "${args[@]}" --output "$OUT" > "$OUT/probe.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
if [[ "$rc" -ne 0 ]]; then
  echo "phase=$phase result=FAIL exit_code=$rc evidence=$OUT"
  exit "$rc"
fi
if [[ "$phase" == preflight ]]; then
  /usr/bin/python3 ai/evidence/prearm_cooperative_server_stop/validate.py "$OUT" > "$OUT/validator.log" 2>&1
  cp "$OUT/validator.log" "$OUT/strict_pass_current.json"
else
  /usr/bin/python3 ai/evidence/b1b_fault_closure_current_20261208/validate_fault_current.py "$OUT" > "$OUT/validator.log" 2>&1
  cp "$OUT/validator.log" "$OUT/strict_pass_current.json"
fi
echo "phase=$phase result=PASS exit_code=0 evidence=$OUT"
cat "$OUT/strict_pass_current.json"
