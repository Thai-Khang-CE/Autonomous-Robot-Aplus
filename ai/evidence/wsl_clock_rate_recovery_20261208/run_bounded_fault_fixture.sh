#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
BASE="$ROOT/ai/evidence/wsl_clock_rate_recovery_20261208"
phase="${1:?preflight|policy_readiness|moving_stop|timeout|sensor_loss|bounded_navigation}"
case "$phase" in preflight|policy_readiness|moving_stop|timeout|sensor_loss|bounded_navigation) ;; *) exit 2 ;; esac
suffix=01
if [[ "$phase" == preflight ]]; then suffix=02; fi
run_name="fixture_${phase}_${suffix}"
OUT="$BASE/$run_name"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY ROBOT_APLUS_TRACE_PATH ROBOT_APLUS_GZ_TRACE_PATH ROBOT_APLUS_LIFECYCLE_TRACE_PATH
/usr/bin/python3 "$BASE/verify_clock_profile_v2.py" "$run_name" > "$BASE/$run_name.clock_check.log"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=173 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GZ_PARTITION="robot_aplus_qualification_clock_verified_${phase}_$$"
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
mkdir "$OUT"
args=(/usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase "$phase" --output "$OUT")
if [[ "$phase" == preflight ]]; then
 args+=(--verify-zero-arm --zero-arm-observation-seconds 1.0 --verify-scheduled-abort)
else
 args+=(--preflight "$BASE/fixture_preflight_02/approved_policy_fixture.json")
 if [[ "$phase" != moving_stop ]]; then
  algorithm=sac
  sha=9410c0cdd7c226fa459f6b49dfd46e9e13285abfca66959c0d5b8c0d160a3f54
  if [[ "$phase" == sensor_loss ]]; then
   algorithm=ppo
   sha=0c4f66119aa1ad32b08a89e192f206de455d395fc8a3a02cf201c4cb0ba420b5
  fi
  args+=(--algorithm "$algorithm" --checkpoint "/mnt/c/Users/Viet.Nguyen.Van/projects/robot-aplus-week9-rl/results/$algorithm/extended_seed0/final_model.zip" --expected-sha256 "$sha")
 fi
fi
printf '%q ' "${args[@]}" > "$OUT/run_command.txt"
ros2 pkg prefix robot_aplus_simulation > "$OUT/overlay.txt"
ros2 pkg prefix ros_gz_bridge >> "$OUT/overlay.txt"
set +e
timeout -k 6s -s INT 85s "${args[@]}" > "$OUT/probe.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
echo "phase=$phase exit_code=$rc evidence=$OUT"
exit "$rc"
