#!/usr/bin/env bash
set -eo pipefail
umask 077
ROOT=/home/nvviet05/robot_aplus_ws/repo
cd "$ROOT"
run_index="${1:?run index required}"
[[ "$run_index" =~ ^(0[1-9]|10)$ ]]
OUT="$ROOT/ai/evidence/b1b_fault_closure_current_20261208/abort_path_diagnosis/zero_qualification_domain_checked/run_$run_index"
test ! -e "$OUT"
source /opt/ros/jazzy/setup.bash
source /home/nvviet05/robot_aplus_ws/audit_sandbox/arm_probe_verification_20261208/install/setup.bash
source /home/nvviet05/robot_aplus_ws/bridge_diagnostic/install/setup.bash
export PYTHONPATH="$ROOT/ai/src:/home/nvviet05/robot_aplus_ws/audit_sandbox/ai_source/.venv/lib/python3.12/site-packages:$ROOT/ai/scripts:/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/opt/gz_sim_vendor/lib/python:/opt/ros/jazzy/opt/sdformat_vendor/lib/python:/opt/ros/jazzy/opt/gz_transport_vendor/lib/python:/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python:/opt/ros/jazzy/opt/gz_math_vendor/lib/python"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=$((83 + 10#$run_index)) RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Keep default DDS participant ports below the Linux ephemeral port range.
(( ROS_DOMAIN_ID >= 0 && ROS_DOMAIN_ID <= 101 )) || exit 2
unset ROS_STATIC_PEERS ROBOT_APLUS_OWNER_IDENTITY
export GZ_PARTITION=robot_aplus_qualification_scheduled_abort_domain_checked_batch_$run_index
export BRIDGE_TRACE_DIR="$OUT" ROBOT_APLUS_TRACE_MODE=expanded
mkdir "$OUT"
args=(/usr/bin/python3 ai/scripts/verify_policy_navigation.py --phase preflight --verify-zero-arm --zero-arm-observation-seconds 1.0 --verify-scheduled-abort --output "$OUT")
printf '%q ' "${args[@]}" > "$OUT/run_command.txt"
set +e
timeout -k 6s -s INT 85s "${args[@]}" > "$OUT/probe.log" 2>&1
rc=$?
set -e
printf '%s\n' "$rc" > "$OUT/probe_exit.txt"
if [[ "$rc" != 0 ]]; then exit "$rc"; fi
/usr/bin/python3 "$ROOT/ai/evidence/b1b_fault_closure_current_20261208/validate_current_preflight.py" "$OUT" > "$OUT/validator.log" 2>&1
cat "$OUT/validator.log"
